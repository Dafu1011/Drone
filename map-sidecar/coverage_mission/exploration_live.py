"""Live execution of the prediction planner, with measured depth as the only evidence.

The public API never touches AirSim. A single queue worker owns its RPC client;
the adapter's existing continuous setpoint worker owns its own client. Planning
is pure CPU work on a separate thread and can never prevent stop/return handling.
"""
import copy
import io
import json
import math
import os
from pathlib import Path
import queue
import subprocess
import threading
import time
from types import SimpleNamespace
import uuid

import numpy as np
from PIL import Image

from .flight_start import TakeoffGroundError, ground_column_height, takeoff_ground_refusal
from .m1.camera_fov import Pose
from .planner import Config, Planner
from .world import World, navigation_surface


ROOT = Path(__file__).resolve().parents[1]
CONTROLLER_LOCK = ROOT / 'coverage_runs/exploration/controller.lock'
PREFLIGHT_FRAME_TIMEOUT = 3.
OBSTACLE_HEIGHT_MARGIN = 6.


class _UnsafeRoute(ValueError):
    """A structurally valid route no longer clears execution navigation."""


class ControllerLease:
    """Atomic local ownership lock; never steals a stale or airborne lease."""
    def __init__(self, path=None):
        self.path = Path(path or CONTROLLER_LOCK)
        self.token = None

    def acquire(self, owner='exploration', port=41451, vehicle=''):
        if self.token:
            raise RuntimeError('This session already owns the controller lease')
        self.path.parent.mkdir(parents=True, exist_ok=True)
        token = uuid.uuid4().hex
        try:
            fd = os.open(str(self.path), os.O_CREAT | os.O_EXCL | os.O_WRONLY)
        except FileExistsError:
            raise RuntimeError('Another flight owns the local controller lease')
        try:
            with os.fdopen(fd, 'w', encoding='utf-8') as stream:
                json.dump(dict(token=token, owner=owner, pid=os.getpid(), port=port,
                               vehicle=vehicle, created=time.time()), stream)
        except BaseException:
            self.path.unlink(missing_ok=True)
            raise
        self.token = token
        return token

    def release(self):
        if not self.token:
            return
        try:
            content = json.loads(self.path.read_text(encoding='utf-8'))
            if content.get('token') != self.token:
                raise RuntimeError('Controller lease changed; refusing to remove it')
            self.path.unlink()
        except FileNotFoundError:
            pass
        self.token = None

    @classmethod
    def occupied(cls, path=None):
        return Path(path or CONTROLLER_LOCK).exists()


def _number(value, name, low, high):
    if isinstance(value, bool) or not isinstance(value, (int, float)):
        raise ValueError(name + ' must be a finite number')
    value = float(value)
    if not np.isfinite(value) or not low <= value <= high:
        raise ValueError('%s must be between %g and %g' % (name, low, high))
    return value


def camera_settings(camera):
    return dict(width=int(camera.width), height=int(camera.height),
                hfov=float(np.degrees(2*np.arctan(camera.width/(2*camera.K[0, 0])))),
                vfov=float(np.degrees(2*np.arctan(camera.height/(2*camera.K[1, 1])))),
                aspect=float(camera.width/camera.height), K=camera.K.tolist(),
                distortion=camera.dist.tolist(), maxRange=float(camera.max_range),
                source='actual AirSim capture and camera info')


def display_rgb_png(raw):
    """AirSim Scene PNGs may have valid RGB but an entirely zero alpha plane."""
    if not raw:
        return b''
    try:
        with Image.open(io.BytesIO(raw)) as frame:
            if frame.mode == 'RGB' and frame.format == 'PNG':
                return bytes(raw)
            output = io.BytesIO()
            frame.convert('RGB').save(output, format='PNG')
            return output.getvalue()
    except (OSError, ValueError):
        return b''  # Invalid RGB must not be advertised as a usable image.


class ExplorationSession:
    """Asynchronous, persistent observe/connect and explicitly started flight.

    ``route_builder`` receives keyword-only world/current/camera/seen/
    budget_remaining/home/navigation/options and returns either a route dict or
    ``{'route': route, 'planning': ...}``. Route frames use the prediction schema
    (pose, kind, time). Predicted visibleCells are never sent to the evidence.
    All public commands return immediately; inspect state.error for failures.
    """
    def __init__(self, world, preview=None, route_builder=None, scene=None,
                 adapter_factory=None, evidence_factory=None, output_root=None,
                 lease_path=None, clock=None, capture_interval=.5):
        self.world, self.preview, self.route_builder = world, preview, route_builder
        self.scene = scene or world.metadata.get('region', world.name)
        self.session_id = uuid.uuid4().hex
        self._run_id = None
        self.output_root = Path(output_root) if output_root is not None else ROOT/'coverage_runs/exploration'
        self._adapter_factory, self._evidence_factory = adapter_factory, evidence_factory
        self._clock = clock or time.monotonic
        self._evidence_started = self._clock()
        self._capture_interval = max(.05, float(capture_interval))
        self._lock = threading.RLock()
        self._compute_lock = threading.Lock()
        self._commands, self._plans = queue.Queue(), queue.Queue()
        self._worker = None
        self._adapter = None
        self._evidence = None
        self._lease = ControllerLease(lease_path)
        self._running = False
        self._phase = 'disconnected'
        self._started = None
        self._ended = None
        self._disconnect_after = False
        self._stop_requested = threading.Event()
        self._paused = False
        self._options = {}
        self._connect_options = {}
        self._generation = 0
        self._plan_task = None
        self._frames = []
        self._frame_index = 0
        self._dwell_until = None
        self._translation_progress = None
        self._last_capture = -float('inf')
        self._sensor_stamp = None
        self._last_replan = -float('inf')
        self._last_record = -float('inf')
        self._latest_rgb = b''
        self._camera_meta = {}
        self._body = self._camera_pose = self._camera = None
        self._planner = self._home = None
        self._observation_geometry = None
        self._return_path = None
        self._return_index = 0
        self._obstacle_votes = {}
        self._obstacle_revision = 0
        self._evidence_frozen = False
        self.console_publisher = None
        self._snapshot = dict(sessionId=self.session_id, status='disconnected', connected=False,
                              mode='observation', scene=self.scene, vehiclePose=None,
                              cameraPose=None, cameraSettings=None, metrics={}, elapsed=0.,
                              budget=0., flightActive=False, trail=[], plan=None, planRevision=0,
                              evidence=None, reason=None, error=None, landing=None,
                              sensorTimestamp=None, sensorFrameStamp=None, rgbTimestamp=None, rgbFrameStamp=None,
                              timestamp=None, frameStamp=None, commandPending=None, executionError=None, returnError=None,
                              recordingErrors=[], executionMode='dynamic', routeExecution=None, landingRetryMode='landing')

    def _configure_navigation(self, planner):
        from .search_targets import configure_navigation
        configure_navigation(SimpleNamespace(world=self.world, planner=planner))
        if planner.navigation is None:
            w = self.world
            margin = planner.cfg.obstacle_height_margin
            planner.navigation = World(list(w.bounds), w.resolution, navigation_surface(w, margin),
                                       w.ground.copy(), w.target.copy(), w.name, [],
                                       dict(w.metadata, obstacleHeightMargin=margin))

    def _parked_ground_warning(self, clearance):
        # Called under the session lock. Only diagnose the measured parked pose.
        # A ground-contact anchor can correct a clear column, so leave that case to preflight.
        state = self._snapshot
        if (self._phase not in ('readonly', 'error') or not state['connected']
                or state.get('vehicleLanded') is not True or not state.get('insideScene')
                or self._flight() or self._claim_pending() or state.get('externalControllerActive')):
            return None
        if self._observation_geometry is None:
            geometry = SimpleNamespace(world=self.world, navigation=None,
                                       cfg=SimpleNamespace(obstacle_height_margin=OBSTACLE_HEIGHT_MARGIN))
            self._configure_navigation(geometry)
            self._observation_geometry = geometry
        pose = state['vehiclePose']
        return self._column_warning(self._observation_geometry, [pose['x'], pose['y']], pose['z'], clearance)

    @staticmethod
    def _column_warning(planner, xy, body_height, clearance):
        nav = planner.navigation
        i, j = nav.index(xy)
        ground = float(nav.ground[j, i])
        upper = ground_column_height(planner, xy, clearance)
        if np.isfinite([body_height, ground, upper]).all() and upper > ground + .5:
            return takeoff_ground_refusal(body_height, ground, upper, clearance)
        return None

    def _supports_parked_setup(self):
        return (self.world.metadata.get('source') == 'atlas'
                and self.scene in ('Scene1', 'Scene2', 'Scene3', 'Scene4', 'Scene5', 'Scene6'))

    def state(self, clearance=None):
        with self._lock:
            result = copy.deepcopy(self._snapshot)
            radius = self._options.get('clearance', 3.) if clearance is None else _number(clearance, 'clearance', 1, 6)
            result['groundWarning'] = self._parked_ground_warning(radius)
            result['parkedSetupAvailable'] = self._supports_parked_setup()
            # start_control owns the aircraft throughout takeoff, before it
            # returns the ready pose. Reading this flag needs no RPC and keeps
            # ownership truthful while that synchronous startup call runs.
            result['flightActive'] = bool(self._adapter and self._adapter.control)
            result['controlAcquisitionPending'] = self._claim_pending()
            if self._started is not None:
                result['elapsed'] = max(0., (self._ended or self._clock())-self._started)
                result['remaining'] = max(0., result['budget']-result['elapsed'])
            result['workerActive'] = bool(self._worker and self._worker.is_alive())
            return result

    def camera(self):
        with self._lock:
            metadata = copy.deepcopy(self._camera_meta)
            received = metadata.get('timestamp')
            metadata['fresh'] = bool(self._snapshot['connected'] and received is not None
                                     and 0 <= time.time()-received <= 6.)
            return self._latest_rgb, metadata

    def _update(self, **values):
        with self._lock:
            self._snapshot.update(values)

    def _saved_route(self):
        return self._options.get('executionMode') == 'saved-route'

    def _route_progress(self, **changes):
        if not self._saved_route():
            return
        with self._lock:
            progress = dict(self._snapshot.get('routeExecution') or {})
            progress.update(changes)
            self._snapshot['routeExecution'] = progress

    def _update_obstacles(self, hits, stamp, body):
        """Two fresh coherent depth frames may only raise an already-known H."""
        nav = self._planner.navigation
        if nav is None:
            return
        maxima = {}
        for hit in hits:
            xyz = np.asarray([hit['x'], hit['y'], hit['z']], float)
            if not np.isfinite(xyz).all() or np.linalg.norm(xyz-body.position) < 1.5:
                continue
            i, j = nav.index(xyz[:2])
            if not (0 <= i < nav.w and 0 <= j < nav.h):
                continue
            height = float(nav.surface[j, i])
            if not np.isfinite(height) or xyz[2] <= height+.8:
                continue
            key = int(j*nav.w+i)
            maxima[key] = max(maxima.get(key, -float('inf')), float(xyz[2]))
        changed = []
        for key, height in maxima.items():
            previous = self._obstacle_votes.get(key)
            if previous and previous[0] != stamp and abs(height-previous[1]) <= 1.:
                nav.surface.ravel()[key] = max(nav.surface.ravel()[key], min(height, previous[1])+.5)
                changed.append(key)
                self._obstacle_votes.pop(key, None)
            else:
                self._obstacle_votes[key] = (stamp, height)
        if len(self._obstacle_votes) > 10000:
            self._obstacle_votes = {key:value for key,value in self._obstacle_votes.items() if value[0] == stamp}
        if not changed:
            return
        nav._inflated.clear()
        self._planner.route_cache.clear()
        self._obstacle_revision += 1
        self._update(obstacleRevision=self._obstacle_revision, correctedObstacleCells=changed)
        if self._phase == 'returning':
            remaining = (self._return_path or [])[self._return_index:]
            if remaining and not self._polyline_safe(body.position, remaining):
                self._adapter.hold()
                self._return_path = None
                self._update(navigationRouteAffected=True)
            return
        # A planning worker is already holding the vehicle. Do not restart its
        # expensive geometry build for each off-route height correction: its
        # result is validated against the newest navigation before any movement.
        if self._phase == 'planning':
            return
        if self._phase == 'running':
            remaining = [frame['pose'].position for frame in self._frames[self._frame_index:]]
            affected = bool(remaining) and not self._polyline_safe(body.position, remaining)
            self._update(navigationRouteAffected=affected)
            if affected:
                self._adapter.hold()
                if self._saved_route():
                    self._update(error='Measured obstacle blocks the saved purple route; its waypoint order is preserved and execution is stopping')
                    self._begin_return('saved-route-blocked')
                    return
                self._frames = []
                self._launch_plan(Pose(body.x, body.y, body.z, self._camera_pose.yaw, self._camera_pose.pitch))

    def _polyline_safe(self, start, points):
        previous = np.asarray(start, float)
        for point in points:
            point = np.asarray(point, float)
            if not self._planner.safe_segment(previous, point):
                return False
            previous = point
        return True

    def _frames_navigation_safe(self, frames, start):
        return (all(self._planner.safe_segment(frame['pose'].position, frame['pose'].position, 1.)
                    for frame in frames) and
                self._polyline_safe(start, [frame['pose'].position for frame in frames]))

    def _enqueue(self, name, options=None):
        with self._lock:
            if name == 'connect':
                if self._worker and self._worker.is_alive():
                    raise ValueError('Session is already connected or connecting')
                self._running = True
                self._worker = threading.Thread(target=self._loop, name='exploration-rpc', daemon=True)
                self._snapshot.update(status='connecting', commandPending=name, error=None)
                self._commands.put((name, dict(options or {})))
                self._worker.start()
            else:
                if not self._running or not self._worker or not self._worker.is_alive():
                    # A reconnect can race with a previous disconnect (for
                    # example from another open tab). Already disconnected is
                    # success, not a reason to demand a connection first.
                    # Never use this shortcut to hide retained flight control.
                    if ((name == 'disconnect' and (self._phase in ('complete', 'disconnected') or self._snapshot.get('takeoffRefusal'))
                         or name == 'stop' and self._phase == 'complete')
                            and not self._flight() and not self._claim_pending()):
                        return self.state()
                    raise ValueError('Connect the exploration session first')
                if self._claim_pending() and name not in ('stop', 'disconnect'):
                    raise ValueError('请先核实上次申请的 API 控制状态。')
                if name == 'start':
                    radius = _number((options or {}).get('clearance', 3.), 'clearance', 1, 6)
                    warning = self._parked_ground_warning(radius)
                    if warning and not ((options or {}).get('prepareSceneStart') is True and self._supports_parked_setup()):
                        raise ValueError(warning['message'])
                if name in ('stop', 'disconnect'):
                    if self._phase in ('landing', 'returning'):
                        if name == 'disconnect':
                            self._disconnect_after = True
                        return self.state()
                    if name == 'stop' and self._phase == 'complete':
                        return self.state()
                    if self._snapshot.get('commandPending') == name:
                        return self.state()
                    self._stop_requested.set()
                self._snapshot['commandPending'] = name
                self._commands.put((name, dict(options or {})))
        return self.state()

    def connect(self, options=None): return self._enqueue('connect', options)
    def start(self, options=None): return self._enqueue('start', options)
    def pause(self): return self._enqueue('pause')
    def resume(self): return self._enqueue('resume')
    def stop(self): return self._enqueue('stop')
    def disconnect(self): return self._enqueue('disconnect')

    def _elapsed(self):
        return 0. if self._started is None else max(0., (self._ended or self._clock())-self._started)

    def _remaining(self):
        return max(0., self._options.get('budget', 0.)-self._elapsed())

    def _flight(self):
        return bool(self._adapter and self._adapter.control)

    def _claim_pending(self):
        return bool(getattr(self._adapter, 'control_acquisition_pending', False))

    def _loop(self):
        try:
            while self._running:
                try:
                    while self._running:
                        name, options = self._commands.get_nowait()
                        try:
                            self._command(name, options)
                        except Exception as exc:
                            self._failure(self._connect_error(exc) if name == 'connect' else exc)
                            if name == 'connect' and not self._flight() and not self._claim_pending():
                                self._running = False
                        finally:
                            self._update(commandPending=None)
                except queue.Empty:
                    pass
                if not self._running:
                    break
                try:
                    if self._adapter and self._clock()-self._last_capture >= self._capture_interval:
                        self._capture()
                    self._poll_plan()
                    if self._flight():
                        self._flight_tick()
                    if self._running and self._clock()-self._last_record > 3.:
                        self._record()
                except Exception as exc:
                    observation_failed = self._phase == 'readonly' and not self._flight() and not self._claim_pending()
                    self._failure(self._connect_error(exc) if observation_failed else exc)
                    if observation_failed:
                        self._running = False
                self._stop_requested.wait(.04) if not self._stop_requested.is_set() else time.sleep(.04)
        finally:
            # Unexpected worker exit cannot skip the tested landing workflow.
            if self._flight():
                self._land()
            released = not self._flight() and not self._claim_pending()
            if released:
                try:
                    self._lease.release()
                except Exception as exc:
                    with self._lock:
                        self._snapshot['recordingErrors'].append('Controller lease cleanup: ' + str(exc))
                if self._adapter:
                    try:
                        self._adapter.close()
                    except Exception as exc:
                        self._update(connectionError=str(exc))
                self._update(status=self._phase, connected=False, flightActive=False, commandPending=None)
            self._record(force=self._ended is not None or bool(self._snapshot.get('takeoffRefusal')), worker_finished=released)

    def _connect_error(self, exc):
        if os.name != 'nt' or 'timed out' not in str(exc).lower():
            return exc
        port = self._connect_options.get('port', 41451)
        try:
            rows = subprocess.run(['netstat', '-ano', '-p', 'tcp'], capture_output=True,
                                  timeout=3., creationflags=getattr(subprocess, 'CREATE_NO_WINDOW', 0)).stdout.splitlines()
        except (OSError, subprocess.TimeoutExpired):
            return exc
        endpoints = {f'127.0.0.1:{port}'.encode(), f'0.0.0.0:{port}'.encode()}
        owners = set()
        for row in rows:
            fields = row.split()
            if (len(fields) == 5 and fields[0] == b'TCP' and fields[1] in endpoints
                    and fields[2] == b'0.0.0.0:0' and fields[4].isdigit()):
                owners.add(int(fields[4]))
        if len(owners) > 1:
            pids = '、'.join(str(pid) for pid in sorted(owners))
            return RuntimeError(f'AirSim 连接超时。多个进程同时监听端口 {port}（PID {pids}）。请保留要使用的仿真实例，再重新连接实时观测。')
        return exc

    def _command(self, name, options):
        if name == 'connect':
            from .airsim_adapter import AirSimAdapter
            from .exploration_evidence import ExplorationEvidence
            factory = self._adapter_factory or AirSimAdapter
            self._connect_options = dict(port=int(options.get('port', 41451)),
                                         vehicle=str(options.get('vehicle', '')),
                                         camera=str(options.get('camera', '0')))
            self._adapter = factory(self.world, control=False, **self._connect_options)
            self._evidence = (self._evidence_factory or ExplorationEvidence)(self.world, self.preview)
            self._phase = 'readonly'
            self._update(connected=True, status='connecting', mode='observation',
                         identity=getattr(self._adapter, 'identity_report', None), error=None)
            self._capture()
            self._update(status='readonly')
        elif name == 'start':
            self._begin(options)
        elif name == 'pause':
            if self._phase in ('running', 'planning', 'paused'):
                self._paused = True
                self._translation_progress = None
                self._adapter.hold()
                self._update(status='paused')
        elif name == 'resume':
            if self._phase in ('running', 'planning', 'paused'):
                self._paused = False
                self._update(status='planning' if self._plan_task else 'running')
        elif name in ('stop', 'disconnect'):
            self._disconnect_after = name == 'disconnect' or self._disconnect_after
            self._generation += 1
            self._plan_task = None
            if self._claim_pending():
                if self._adapter.reconcile_control_acquisition():
                    self._land()
                    return
                self._lease.release()
                self._stop_requested.clear()
                self._phase = 'disconnected' if self._disconnect_after else 'readonly'
                self._update(status=self._phase, error=None, reason='已核实 API 控制权未取得，本次启动已取消')
                if self._disconnect_after:
                    self._running = False
            elif self._phase == 'landing_failed' and self._flight():
                self._land()
            elif self._phase in ('returning', 'landing') or (name == 'stop' and self._phase == 'complete'):
                return
            elif self._flight():
                self._begin_return('user-' + name)
            else:
                self._phase = 'readonly'
                self._update(status='readonly', reason='user-' + name)
                self._stop_requested.clear()
                if self._disconnect_after:
                    self._phase = 'disconnected'
                    self._update(status='disconnected')
                    self._running = False

    def _capture(self):
        body = self._adapter.vehicle_pose()
        landed = getattr(self._adapter, 'last_pose_landed', None)
        pose, camera, rotation, depth, stamp = self._adapter.capture()
        external_control = (not self._flight() and not self._claim_pending() and bool(self._adapter.client.isApiControlEnabled(
            vehicle_name=self._adapter.vehicle)))
        self._body, self._camera_pose, self._camera = body, pose, camera
        self._last_capture = self._clock()
        new_frame = stamp > 0 and (self._sensor_stamp is None or stamp > self._sensor_stamp)
        if self._evidence_frozen:
            report = dict(accepted=False, reason='mission evidence finalized', obstacleHits=[])
        elif not new_frame:
            report = dict(accepted=False, reason='Duplicate or regressing frame timestamp', obstacleHits=[])
        else:
            report = self._evidence.observe(camera, pose, rotation, depth, stamp,
                                            max(0., self._clock()-self._evidence_started), body)
        settings = camera_settings(camera)
        accepted = bool(report.get('accepted'))
        rgb_stamp = int(getattr(self._adapter, 'latest_rgb_stamp', 0) or 0)
        rgb = (display_rgb_png(getattr(self._adapter, 'latest_rgb', b'') or b'')
               if rgb_stamp > self._camera_meta.get('rgbStamp', 0) else None)
        with self._lock:
            values = dict(vehiclePose=body.public(), vehicleLanded=landed, insideScene=self._inside_scene(body), cameraPose=pose.public(),
                          cameraSettings=settings, observation=report,
                          evidence=self._evidence.public(), metrics=self._evidence.metrics(),
                          flightActive=self._flight(), elapsed=self._elapsed(),
                          externalControllerActive=external_control,
                          controllerAvailable=not external_control and not self._claim_pending(),
                          evidenceElapsed=max(0., self._clock()-self._evidence_started))
            received_at = time.time()
            if rgb:
                self._latest_rgb = rgb
                self._camera_meta = dict(settings, frameStamp=rgb_stamp, timestamp=received_at,
                                         rgbStamp=rgb_stamp, pose=pose.public())
                values.update(rgbTimestamp=received_at, rgbFrameStamp=rgb_stamp)
            if new_frame:
                self._sensor_stamp = stamp
                values.update(sensorTimestamp=received_at, sensorFrameStamp=int(stamp))
            if accepted:
                values.update(timestamp=received_at, frameStamp=int(stamp))
                trail = self._snapshot['trail']
                if self._started is not None and (not trail or np.linalg.norm(
                        body.position-np.asarray(trail[-1]['position'])) > .15):
                    trail.append(dict(position=body.position.tolist(), yaw=body.yaw,
                                      elapsed=self._elapsed(), stamp=int(stamp)))
                    if len(trail) > 10000:
                        del trail[:len(trail)-10000]
            self._snapshot.update(values)
        if accepted and self._planner is not None and self._flight():
            self._update_obstacles(report.get('obstacleHits', []), int(stamp), body)
        return accepted

    def _require_fresh_observation(self):
        deadline = self._clock() + PREFLIGHT_FRAME_TIMEOUT
        while not self._stop_requested.is_set():
            if self._capture():
                return
            if self._clock() >= deadline:
                reason = self._snapshot['observation'].get('reason') or 'invalid depth'
                raise RuntimeError('起飞前未获得新的有效深度帧。相机报告：' + reason)
            self._stop_requested.wait(.1)
        raise RuntimeError('Start cancelled before arming')

    def _inside_scene(self, pose):
        west, south, east, north = self.world.bounds
        return bool(west <= pose.x < east and south <= pose.y < north)

    def _settings(self, source):
        source = dict(source or {})
        if source.get('scene', self.scene) != self.scene:
            raise ValueError('Connected Scene cannot change during an exploration session')
        fallback = (self.preview or {}).get('options', {})
        heights = fallback.get('heights', [30.])
        settings = dict(height=_number(source.get('height', heights[0]), 'height', 5, 60),
                        budget=_number(source.get('budget', 300.), 'budget', 60, 1800),
                        speed=_number(source.get('speed', 2.), 'speed', 1, 3),
                        maxAltitude=_number(source.get('maxAltitude', 60.), 'maxAltitude', 10, 60),
                        clearance=_number(source.get('clearance', 3.), 'clearance', 1, 6),
                        replanInterval=_number(source.get('replanInterval', 30.), 'replanInterval', 20, 120),
                        planningTimeout=_number(source.get('planningTimeout', 90.), 'planningTimeout', 5, 180),
                        reserve=20., returnFactor=2., obstacleHeightMargin=OBSTACLE_HEIGHT_MARGIN)
        mode = source.get('executionMode', 'dynamic')
        if mode not in ('dynamic', 'saved-route'):
            raise ValueError('executionMode must be dynamic or saved-route')
        settings['executionMode'] = mode
        settings['datum'] = float(np.median(self.world.ground[np.isfinite(self.world.ground)]))
        settings['targetAltitude'] = settings['datum']+settings['height']
        if settings['targetAltitude'] > settings['maxAltitude']:
            raise ValueError('Selected common-datum height exceeds the 60 m flight altitude bound')
        return settings

    def _ownership_check(self):
        if self._adapter.client.isApiControlEnabled(vehicle_name=self._adapter.vehicle):
            raise RuntimeError('Another controller owns API control; exploration will not consume a handoff lease')
        # No adapter may silently terminate an existing in-process controller.
        from .airsim_adapter import AirSimAdapter
        previous = AirSimAdapter.active_controller
        if previous is not None and previous is not self._adapter and getattr(previous, 'control', False):
            raise RuntimeError('Another in-process flight controller is active')

    def _prepare_scene_start(self, parked=None):
        """Calibrate from the parked position locally, or a public entry for a scene change."""
        from .flight_start import dataset_ground_candidates
        from .scene_start import prepare_dataset_start
        from .search_targets import scene_dataset_starts

        height = self._options['height']
        if parked is not None:
            start = dict(region=self.scene, source='current parked simulator position',
                         setupReason='blocked-takeoff-column', initialNED=[parked.y, parked.x, -parked.z, 0., 0., parked.yaw])
        else:
            frames = self.route_builder.source.get('frames', [])
            if len(frames) < 2:
                raise ValueError('The selected purple route is empty')
            entry = frames[0]['pose']
            starts = sorted(scene_dataset_starts(ROOT, self.scene), key=lambda s:
                            np.hypot(s['initialNED'][1]-entry['x'], s['initialNED'][0]-entry['y']))
            for start in starts:
                if next(dataset_ground_candidates(self._planner, start['initialNED'], height), None) is not None:
                    break
            else:
                raise RuntimeError('No calibrated public ground start is available in ' + self.scene)

        path = self.output_root/self.session_id/self._run_id/'scene-setup.json'
        self._lease.acquire(self.session_id, port=self._connect_options['port'], vehicle=self._adapter.vehicle)
        try:
            self._ownership_check()
            if self._stop_requested.is_set():
                raise RuntimeError('Scene setup cancelled before placement')
            report = prepare_dataset_start(self._adapter, self._planner, start, height, audit_path=path)
            # Discard queued camera frames from before the parked placement settled.
            if report.get('simTimestamp') is not None:
                self._sensor_stamp = max(self._sensor_stamp or 0, int(report['simTimestamp']))
            self._update(sceneSetup=report)
        finally:
            self._lease.release()

    def _begin(self, source):
        if self._flight() or self._phase == 'preflight':
            raise RuntimeError('Exploration is already preparing or controlling a flight')
        if not self.route_builder:
            raise RuntimeError('The prediction route builder is not configured')
        self._options = self._settings(source)
        self._ownership_check()
        # Each explicitly started flight is a new evidence run. Observation-only
        # viewing and previous flights cannot prepaint its coverage denominator.
        from .exploration_evidence import ExplorationEvidence
        self._evidence = (self._evidence_factory or ExplorationEvidence)(self.world, self.preview)
        self._evidence_started = self._clock()
        self._run_id = uuid.uuid4().hex
        self._started = self._ended = None
        self._obstacle_votes.clear()
        self._obstacle_revision = 0
        self._evidence_frozen = False
        self._phase = 'preflight'
        self._update(status='preflight', budget=self._options['budget'], settings=self._options,
                     error=None, executionError=None, returnError=None, reason=None,
                     sceneSetup=None, landing=None, landingProgress=None, takeoffRefusal=None,
                     searchStoppedAt=None, stopReason=None, preflight=None, home=None, timestamp=None, frameStamp=None,
                     runId=self._run_id, record=None, obstacleRevision=0, correctedObstacleCells=[],
                     plan=None, planFrame=0, planRevision=0, trail=[], metrics={}, evidence=None,
                     executionMode=self._options['executionMode'], routeExecution=None,
                     requestedRoute=getattr(self.route_builder, 'source_identity', None) if self._saved_route() else None)
        current = self._adapter.vehicle_pose()
        outside = not self._inside_scene(current)
        prepare = source.get('prepareSceneStart') is True and self._supports_parked_setup()
        if outside and not (self._saved_route() and prepare):
            raise RuntimeError('Actual vehicle position is outside the selected Scene ROI')
        cfg = Config(budget=self._options['budget'], speed=self._options['speed'], climb_speed=2.,
                     min_altitude=max(self._options['clearance']+.5, min(10., self._options['targetAltitude']-.5)),
                     max_altitude=self._options['maxAltitude'], clearance=self._options['clearance'],
                     reserve=20., sample_seconds=1., obstacle_height_margin=self._options['obstacleHeightMargin'])
        self._planner = Planner(self.world, self._camera, cfg, current)
        self._configure_navigation(self._planner)
        from .flight_start import ground_contact_anchor, takeoff_target
        flight_state = self._adapter.client.getMultirotorState(vehicle_name=self._adapter.vehicle)
        landed = flight_state.landed_state == self._adapter.airsim.LandedState.Landed
        if prepare and not landed:
            raise RuntimeError('Scene setup requires a landed vehicle; an airborne vehicle will not be repositioned')
        local_setup = prepare and not outside and self._column_warning(
            self._planner, current.position[:2], current.z, self._options['clearance'])
        if outside or local_setup:
            if outside:
                self._prepare_scene_start()
            else:
                self._prepare_scene_start(parked=current)
            self._ownership_check()
            if self._adapter.client.getMultirotorState(vehicle_name=self._adapter.vehicle).landed_state != self._adapter.airsim.LandedState.Landed:
                raise RuntimeError('Aircraft is no longer landed after Scene setup')
        # Only post-setup measurements may enter the new run or its trajectory.
        self._evidence_started = self._clock()
        self._require_fresh_observation()
        current = self._body
        if not self._inside_scene(current):
            raise RuntimeError('Actual vehicle position is outside the selected Scene ROI')
        i, j = self.world.index(current.position[:2])
        self._takeoff_height = None
        if landed:
            anchor = ground_contact_anchor(self._planner, current,
                       self._adapter.client.simGetCollisionInfo(vehicle_name=self._adapter.vehicle))
            ground = float(anchor['ground']) if anchor else float(self.world.ground[j, i])
            self._takeoff_height = self._options['targetAltitude']-ground
            target, _ = takeoff_target(self._planner, current, self._takeoff_height, anchor)
        else:
            if flight_state.landed_state != self._adapter.airsim.LandedState.Flying:
                raise RuntimeError('Unrecognized aircraft state')
            if not self._planner.safe_segment(current.position, current.position):
                raise RuntimeError('Actual airborne start violates ROI or clearance limits')
            target = Pose(current.x, current.y, self._options['targetAltitude'], current.yaw, self._camera_pose.pitch)
            if abs(target.z-current.z) > 1.:
                raise RuntimeError('Airborne start must already match the selected fixed-height layer')
        self._home = Pose(target.x, target.y, target.z, self._camera_pose.yaw, self._camera_pose.pitch)
        self._planner.home = self._home
        self._phase = 'preflight'
        self._paused = False
        self._disconnect_after = False
        self._started = self._ended = None
        self._update(status='preflight', mode='exploration', error=None, reason=None, stopReason=None,
                     landing=None, landingProgress=None, trail=[], searchStoppedAt=None,
                     preflight=dict(actualStart=current.public(), plannedReady=self._home.public(),
                                    localTakeoffHeight=self._takeoff_height, teleportUsed=bool(self._snapshot.get('sceneSetup')),
                                    offlinePlanningExcludedFromBudget=True))
        self._launch_plan(self._home, initial=True)

    def _launch_plan(self, current, initial=False):
        if self._plan_task:
            return
        if self._saved_route() and not initial:
            # An explicitly selected route is immutable. Replanning it would
            # silently replace the user's purple route with another mission.
            self._update(error='Saved-route execution cannot request a replacement survey route')
            self._begin_return('saved-route-blocked')
            return
        self._generation += 1
        generation = self._generation
        started = self._clock()
        self._plan_task = dict(generation=generation, started=started, initial=initial,
                               current=current, camera=copy.deepcopy(self._camera),
                               navigationRevision=self._obstacle_revision)
        kwargs = dict(world=self.world, current=current, camera=copy.deepcopy(self._camera),
                      seen=self._evidence.ground_seen.copy(), budget_remaining=self._remaining() if not initial else self._options['budget'],
                      home=self._home, navigation=copy.deepcopy(self._planner.navigation), options=dict(self._options))
        def compute():
            # Cached geometry builders mutate their own caches. Cancellation
            # discards results, and this lock also prevents an invalidated old
            # computation from racing its replacement or a restarted flight.
            with self._compute_lock:
                if generation != self._generation:
                    return
                try:
                    self._plans.put((generation, self.route_builder(**kwargs), None))
                except BaseException as exc:
                    self._plans.put((generation, None, exc))
        threading.Thread(target=compute, name='exploration-plan', daemon=True).start()
        if not initial:
            self._adapter.hold()
            self._phase = 'planning'
            self._update(status='paused' if self._paused else 'planning')
        self._update(planning=dict(active=True, initial=initial, startedElapsed=self._elapsed()))

    def _poll_plan(self):
        task = self._plan_task
        if task and self._clock()-task['started'] > self._options['planningTimeout']:
            self._generation += 1
            self._plan_task = None
            raise RuntimeError('Prediction planning exceeded its bounded time allowance')
        while True:
            try:
                generation, result, error = self._plans.get_nowait()
            except queue.Empty:
                break
            task = self._plan_task
            if not task or task['generation'] != generation or generation != self._generation:
                continue
            self._plan_task = None
            if error:
                raise RuntimeError('Prediction route planning failed: ' + str(error))
            if self._stop_requested.is_set():
                continue
            route = result.get('route', result)
            if self._saved_route():
                execution = copy.deepcopy(result.get('routeExecution', {}))
                self._update(routeExecution=execution)
                if not execution.get('sourceId') or not execution.get('sourceHash'):
                    raise ValueError('Saved route is missing its immutable source identity')
                required = _number(execution.get('requiredBudget'), 'requiredBudget', 0., 1e7)
                estimate = _number(execution.get('estimatedDuration'), 'estimatedDuration', 0., 1e7)
                if estimate > required:
                    raise ValueError('Saved-route estimate exceeds its declared required budget')
                if required > self._options['budget']:
                    raise ValueError('Saved purple route needs at least %.1f s including execution and return reserve; configured budget is %.1f s' %
                                     (required, self._options['budget']))
            try:
                start = task['current'] if task['initial'] else self._body
                frames = self._validated_frames(route, start.position)
            except _UnsafeRoute:
                if not self._saved_route() and not task['initial'] and task['navigationRevision'] != self._obstacle_revision:
                    self._update(reason='Measured obstacles invalidate the planned route; rebuilding from current pose')
                    self._launch_plan(Pose(self._body.x, self._body.y, self._body.z,
                                           self._camera_pose.yaw, self._camera_pose.pitch))
                    continue
                raise
            if not frames:
                if task['initial']:
                    raise RuntimeError('No executable remaining-coverage route from the actual start')
                self._begin_return('no-remaining-safe-route')
                continue
            with self._lock:
                self._snapshot.update(plan=copy.deepcopy(result), planRevision=self._snapshot['planRevision']+1,
                                      planning=dict(active=False, initial=task['initial'],
                                                    wallSeconds=self._clock()-task['started']))
            self._route_progress(status='validated', totalFrames=len(frames), completedFrames=0)
            self._record(force=True)
            if task['initial']:
                self._start_flight(task)
                if self._phase != 'running':
                    continue
            # Every accepted plan starts from measured body/camera state. A long
            # computation that drifted cannot introduce an unchecked connector.
            if np.linalg.norm(self._body.position-task['current'].position) > 1.25:
                if self._saved_route():
                    self._update(error='Measured takeoff drift invalidates the saved route connector; route was not replaced')
                    self._begin_return('saved-route-start-drift')
                    continue
                self._launch_plan(Pose(self._body.x, self._body.y, self._body.z,
                                       self._camera_pose.yaw, self._camera_pose.pitch))
                continue
            if not self._frames_navigation_safe(frames, self._body.position):
                if self._saved_route():
                    self._update(error='Latest navigation blocks the saved route after takeoff; route was not replaced')
                    self._begin_return('saved-route-blocked')
                    continue
                self._launch_plan(Pose(self._body.x, self._body.y, self._body.z,
                                       self._camera_pose.yaw, self._camera_pose.pitch))
                continue
            self._frames, self._frame_index = frames, 0
            self._dwell_until = None
            self._last_replan = self._clock()
            self._phase = 'running'
            self._update(status='paused' if self._paused else 'running')
            self._route_progress(status='executing')

    def _validated_frames(self, route, start=None):
        if not isinstance(route, dict) or not isinstance(route.get('frames'), list):
            raise ValueError('Prediction planner did not return route.frames')
        frames = []
        previous = 0.
        for frame in route['frames']:
            if not self._saved_route() and frame.get('kind') in ('return', 'complete'):
                break  # Return is recomputed independently from actual telemetry.
            pose = frame.get('pose', frame.get('point', {}))
            values = [float(pose[k]) for k in ('x', 'y', 'z', 'yaw', 'pitch')]
            if not np.isfinite(values).all():
                raise ValueError('Non-finite prediction waypoint')
            target = Pose(*values)
            if abs(target.z-self._options['targetAltitude']) > .5:
                raise ValueError('Prediction changed the selected fixed-height layer')
            if not self._planner.safe_segment(target.position, target.position, 1.):
                raise _UnsafeRoute('Prediction waypoint violates execution navigation clearance')
            when = float(frame.get('time', previous))
            if not np.isfinite(when) or when < previous:
                raise ValueError('Prediction event times must increase')
            kind = str(frame.get('kind', 'transit'))
            dwell = max(1., when-previous) if kind == 'observe' else 0.
            frames.append(dict(pose=target, kind=kind, dwell=dwell,
                               sourceFrame=frame.get('sourceFrame')))
            previous = when
            if kind == 'complete':
                break
        points = [frame['pose'].position for frame in frames]
        if points and not self._polyline_safe(points[0] if start is None else start, points):
            raise _UnsafeRoute('Prediction segment violates execution navigation clearance')
        return frames if any(f['kind'] != 'start' for f in frames) else []

    def _start_flight(self, task):
        self._require_fresh_observation()
        if self._stop_requested.is_set():
            self._update(reason='Start cancelled before arming')
            return
        self._ownership_check()
        preflight = self._snapshot['preflight']
        start = preflight['actualStart']
        if np.linalg.norm(self._body.position[:2]-[start['x'], start['y']]) > .5:
            raise RuntimeError('Aircraft moved during offline preflight; start again from its current pose')
        self._lease.acquire(self.session_id, **{k:self._connect_options[k] for k in ('port', 'vehicle')})
        # AirSimAdapter may inspect this marker to recognize our already-held
        # lease; it is never a handoff token or permission to reuse API control.
        self._adapter.exploration_controller_token = self._lease.token
        try:
            self._ownership_check()
            if self._stop_requested.is_set():
                self._lease.release()
                self._update(reason='Start cancelled before arming')
                return
            self._phase = 'starting'
            self._update(status='starting')
            # Direction-changing camera guard is experimental. Accepted depth
            # instead updates a conservative navigation-only overlay above.
            self._adapter.depth_guard_enabled = False
            self._adapter.depth_guard_clearance = self._options['clearance']
            ready = self._adapter.start_control(planner=self._planner, takeoff_height=self._takeoff_height,
                                                progress=lambda message:self._update(reason=message))
            self._started = self._clock()
            self._ended = None
            self._phase = 'running'
            self._body = ready
            self._home = Pose(ready.x, ready.y, ready.z, self._home.yaw, self._home.pitch)
            self._planner.home = self._home
            self._update(flightActive=True, startup=getattr(self._adapter, 'startup_report', None),
                         home=self._home.public(), reason=None)
            self._capture()
        except BaseException:
            if not self._flight() and not self._claim_pending():
                self._lease.release()
            raise

    def _return_cost(self, position=None):
        pose = position if position is not None else self._body.position
        path = self._planner.path(pose, self._home.position, deadline=time.perf_counter()+1.)
        if path is None:
            return float('inf')
        return self._planner.travel_time(path)*2. + 20.

    def _flight_tick(self):
        if self._phase == 'landing_failed':
            return  # Keep the existing adapter hover and the exclusive lease.
        if self._phase == 'returning':
            self._return_tick()
            return
        if self._phase not in ('running', 'planning'):
            return
        if self._saved_route() and self._frames and not self._plan_task and self._frame_index >= len(self._frames):
            self._route_progress(status='completed', completedFrames=len(self._frames))
            self._begin_return('saved-route-complete')
            return
        reserve = self._return_cost()
        self._update(returnReserve=reserve if np.isfinite(reserve) else None)
        if self._stop_requested.is_set() or self._remaining() <= reserve+3.:
            self._begin_return('user-stop' if self._stop_requested.is_set() else 'return-reserve')
            return
        if self._paused or self._plan_task:
            self._view_alignment = None
            return  # Budget and periodic captures continue while holding.
        # Saved routes keep the explicitly selected order, including original
        # return segments. Only dynamic exploration replaces its survey plan.
        if not self._saved_route() and (self._clock()-self._last_replan >= self._options['replanInterval'] or self._frame_index >= len(self._frames)):
            self._launch_plan(Pose(self._body.x, self._body.y, self._body.z,
                                   self._camera_pose.yaw, self._camera_pose.pitch))
            return
        frame = self._frames[self._frame_index]
        target = frame['pose']

        def view_errors():
            distance = np.linalg.norm(target.position-self._body.position)
            body_yaw = abs((target.yaw-self._body.yaw+180)%360-180)
            camera_yaw = abs((target.yaw-self._camera_pose.yaw+180)%360-180)
            pitch = abs(target.pitch-self._camera_pose.pitch)
            return distance, max(body_yaw, camera_yaw), pitch

        distance, yaw_error, pitch_error = view_errors()
        if distance > .65 or yaw_error > 6. or pitch_error > 3.:
            self._dwell_until = None
            if distance <= .65:
                # A settled vehicle may still be turning. Bound repeated slices
                # if neither the body nor the measured image approaches the view.
                error = max(yaw_error, pitch_error)
                prior = getattr(self, '_view_alignment', None)
                now = self._clock()
                if prior is None or prior[0] is not frame or error <= prior[1]-1.:
                    self._view_alignment = (frame, error, now)
                elif now-prior[2] >= 6.:
                    raise RuntimeError(f'View orientation stalled: yaw error {yaw_error:.1f}°, pitch error {pitch_error:.1f}°')
            else:
                self._view_alignment = None
            self._step_to(target)
            return
        self._view_alignment = None
        if frame['kind'] == 'observe':
            if self._dwell_until is None:
                self._adapter.hold()
                self._dwell_until = self._clock()+frame['dwell']
            if self._clock() < self._dwell_until:
                return
            if not self._capture():  # A duplicate frame cannot complete observation.
                return
            distance, yaw_error, pitch_error = view_errors()
            if distance > .65 or yaw_error > 6. or pitch_error > 3.:
                self._dwell_until = None
                return
        self._frame_index += 1
        self._dwell_until = None
        self._update(planFrame=self._frame_index)
        self._route_progress(completedFrames=self._frame_index, currentSourceFrame=frame.get('sourceFrame'))

    def _step_to(self, target, returning=False):
        current = self._adapter.vehicle_pose()
        delta = target.position-current.position
        distance = float(np.linalg.norm(delta))
        # Each command may be shorter than the adapter's single-move tolerance.
        # Measure cumulative progress toward the actual waypoint across these slices.
        needs_translation = distance >= 1. if returning else distance > .65
        if needs_translation:
            index = self._return_index if returning else self._frame_index
            goal = (self._generation, returning, index, target.x, target.y, target.z)
            prior = self._translation_progress
            now = self._clock()
            if prior is None or prior[0] != goal or distance <= prior[1]-.15:
                self._translation_progress = (goal, distance, now)
            elif now-prior[2] >= 6.:
                raise RuntimeError(f'Waypoint translation stalled: {distance:.2f} m remaining')
        else:
            self._translation_progress = None
        # A bounded move call gives queued stop/pause a chance at least every
        # two seconds, while the separate adapter worker refreshes at 10 Hz.
        step = min(distance, self._options['speed']*1.25)
        xyz = current.position+delta*(step/max(distance, 1e-9))
        # The return corridor constrains position. A multirotor can translate
        # home with its present heading; an observation has a specific heading.
        yaw_delta = 0. if returning else (target.yaw-current.yaw+180)%360-180
        yaw = (current.yaw+float(np.clip(yaw_delta, -60., 60.)))%360
        next_pose = Pose(*xyz, yaw, target.pitch)
        if not self._planner.safe_segment(current.position, next_pose.position):
            if self._saved_route() and not returning:
                self._adapter.hold()
                self._update(error='Measured drift or obstacle update blocks the next saved-route segment')
                self._begin_return('saved-route-blocked')
                return
            raise RuntimeError('Measured drift or updated navigation makes the next segment unsafe')
        timeout = 2.
        if not returning and self._remaining() <= self._return_cost(next_pose.position)+timeout+1.:
            self._begin_return('return-reserve-before-segment')
            return
        try:
            self._adapter.move(next_pose, max(step/self._options['speed'], min(abs(yaw_delta), 60.)/60., .1), timeout)
        except Exception as exc:
            from .airsim_adapter import HeadingTimeout
            from .route_guard import ObservedObstacle, add_obstacles
            if isinstance(exc, HeadingTimeout):
                if returning:
                    # Return has no required view, but it must make progress toward home.
                    remaining = np.linalg.norm(target.position-self._adapter.vehicle_pose().position)
                    progressed = remaining < distance-min(.15, step/2)
                else:
                    progressed = exc.remaining <= min(abs(yaw_delta), 60.)-1.
                if progressed:
                    self._capture()
                    return
            if isinstance(exc, ObservedObstacle):
                add_obstacles(self._planner, exc.points)
                self._adapter.hold()
                self._capture()
                if returning:
                    self._return_path = None
                elif self._saved_route():
                    self._update(error='Measured obstacle blocks the next saved-route segment')
                    self._begin_return('saved-route-blocked')
                else:
                    self._launch_plan(Pose(self._body.x, self._body.y, self._body.z,
                                           self._camera_pose.yaw, self._camera_pose.pitch))
                return
            raise
        self._capture()

    def _begin_return(self, reason):
        self._generation += 1
        self._plan_task = None
        self._paused = False
        self._phase = 'returning'
        self._return_path = None
        self._return_index = 0
        self._update(status='returning', reason=reason, stopReason=reason, planning=dict(active=False),
                     searchStoppedAt=self._snapshot.get('searchStoppedAt') if self._snapshot.get('searchStoppedAt') is not None else self._elapsed())
        self._route_progress(status='completed' if reason == 'saved-route-complete' else 'interrupted', stopReason=reason)
        try:
            self._adapter.hold()
        except Exception as exc:
            # A failed hold must enter landing recovery on this same RPC worker.
            self._update(error=str(exc), returnError=str(exc))
            self._land()

    def _return_tick(self):
        self._body = self._adapter.vehicle_pose()
        if self._return_path is None:
            self._translation_progress = None
            self._return_path = self._planner.path(self._body.position, self._home.position,
                                                   deadline=time.perf_counter()+2.)
            self._return_index = 1
            if not self._return_path:
                self._update(error='No safe return corridor; attempting measured landing at current position')
                self._land()
                return
        if self._return_index >= len(self._return_path):
            self._land()
            return
        point = np.asarray(self._return_path[self._return_index], float)
        if np.linalg.norm(self._body.position-point) < 1.:
            self._return_index += 1
            return
        delta = point-self._body.position
        yaw = float(np.degrees(np.arctan2(delta[0], delta[1]))%360) if np.linalg.norm(delta[:2]) > .1 else self._body.yaw
        self._step_to(Pose(*point, yaw, self._home.pitch), returning=True)

    def _land(self):
        if not self._flight():
            return
        self._phase = 'landing'
        self._ended = self._ended or self._clock()
        self._evidence_frozen = True
        cleanup = getattr(self._adapter, 'landing_cleanup_pending', False)
        self._update(status='landing', landingStartedAt=self._elapsed(),
                     landingProgress='确认停桨和 API 释放状态' if cleanup else '正在稳定悬停并检查着陆点',
                     budgetPolicy='takeoff/offline preflight/landing excluded; survey, pause, online planning and return included')
        try:
            landing = self._adapter.land(progress=lambda message:self._update(landingProgress=message))
            if self._flight() or self._claim_pending():
                raise RuntimeError('Landing did not release aircraft control')
        except Exception as exc:
            self._phase = 'landing_failed'
            cleanup = getattr(self._adapter, 'landing_cleanup_pending', False)
            self._update(status='landing_failed', flightActive=self._flight(),
                         landing=dict(confirmed=False, groundContact=bool(cleanup), cleanupPending=bool(cleanup),
                                      descent=list(getattr(self._adapter, 'landing_descent', []))[-24:],
                                      error=str(exc)), error=str(exc))
            if not cleanup:
                try:
                    self._adapter.hold()
                except Exception:
                    pass
            self._record(force=True)
            return
        # The final position is in the landing receipt. Freeze the last camera
        # observation and let the worker close RPC before publishing completion.
        with self._lock:
            self._phase = 'disconnected' if self._disconnect_after else 'complete'
            self._running = False
            self._stop_requested.clear()
            self._snapshot.update(flightActive=False, landing=landing, elapsed=self._elapsed(),
                                  error=self._snapshot.get('returnError') or self._snapshot.get('executionError'),
                                  landingProgress='已确认接地、停桨和 API 控制权释放')

    def _failure(self, exc):
        self._generation += 1
        self._plan_task = None
        details = {}
        if self._phase == 'returning':
            details['returnError'] = str(exc)
        if self._flight() and self._phase not in ('landing', 'landing_failed') and not self._snapshot.get('executionError'):
            details['executionError'] = str(exc)
        self._update(error=str(exc), planning=dict(active=False), **details)
        if self._claim_pending():
            self._phase = 'ownership_unconfirmed'
            self._update(status=self._phase, controllerAvailable=False)
            self._record(force=True)
            return
        if self._flight():
            # Errors during returning must still run landing, not keep retrying
            # an impossible movement. Failures in survey first attempt return.
            if self._phase in ('starting', 'returning', 'landing'):
                self._land()
            elif self._phase != 'landing_failed':
                self._begin_return('execution-error')
        else:
            if self._phase == 'complete':
                self._last_capture = self._clock()
                return  # Observer failures cannot undo a confirmed mission end.
            failed_preflight = self._phase == 'preflight'
            ground_refused = isinstance(exc, TakeoffGroundError) and self._phase in ('preflight', 'starting')
            self._phase = 'error'
            if ground_refused:
                # The worker's finally block closes the camera and writes one terminal record.
                self._running = False
                self._evidence_frozen = True
                self._update(status='error', flightActive=False, takeoffRefusal=exc.report,
                             stopReason='takeoff-ground-refused')
                return
            self._update(status='error', flightActive=False)
            self._lease.release()
            if failed_preflight:
                self._record(force=True)

    def _record(self, force=False, worker_finished=False):
        self._last_record = self._clock()
        if self._run_id is None and self._started is None and not force:
            return
        snapshot = self.state()
        if worker_finished:
            # Only the final archive write is left. HTTP still checks is_alive()
            # before allowing a new session to replace this one.
            snapshot['workerActive'] = False
        if self.console_publisher is not None and self._run_id is not None:
            try:
                if snapshot.get('status') in ('complete', 'disconnected', 'error') and not snapshot.get('flightActive'):
                    self.console_publisher.finish(snapshot, self._latest_rgb)
                else:
                    self.console_publisher.publish(snapshot, self._latest_rgb, force=force)
            except Exception as exc:
                with self._lock:
                    message = '8770 synchronization: '+str(exc)
                    if message not in self._snapshot['recordingErrors']:
                        self._snapshot['recordingErrors'].append(message)
                    snapshot['recordingErrors'] = list(self._snapshot['recordingErrors'])
        if self._started is None and not force:
            return
        try:
            folder = self.output_root/self.session_id/(self._run_id or 'observation')
            folder.mkdir(parents=True, exist_ok=True)
            destination = folder/'session.json'
            temporary = folder/'session.tmp'
            snapshot['record'] = str(destination)
            temporary.write_text(json.dumps(snapshot, ensure_ascii=False, allow_nan=False), encoding='utf-8')
            temporary.replace(destination)
            self._update(record=str(destination))
        except Exception as exc:
            with self._lock:
                message = str(exc)
                if message not in self._snapshot['recordingErrors']:
                    self._snapshot['recordingErrors'].append(message)

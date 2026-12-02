"""Mock-only safety/lifecycle tests; these never connect to a simulator."""
import json
import io
from pathlib import Path
import tempfile
import threading
import time
from types import SimpleNamespace as NS
import unittest
from unittest.mock import Mock, patch

import numpy as np
from PIL import Image

from .exploration_live import ControllerLease, ExplorationSession, display_rgb_png
from .m1.camera_fov import Camera, Pose
from .planner import Config, Planner
from .world import World


_sample = io.BytesIO()
Image.new('RGB', (8, 6), (20, 100, 220)).save(_sample, format='PNG')
SAMPLE_RGB = _sample.getvalue()


class CameraDisplayTests(unittest.TestCase):
    def test_zero_alpha_airsim_png_displays_original_rgb(self):
        raw = io.BytesIO()
        Image.new('RGBA', (8, 6), (20, 100, 220, 0)).save(raw, format='PNG')
        displayed = Image.open(io.BytesIO(display_rgb_png(raw.getvalue())))
        self.assertEqual(displayed.mode, 'RGB')
        self.assertEqual(displayed.getpixel((3, 3)), (20, 100, 220))
        self.assertEqual(display_rgb_png(b'invalid'), b'')


class Clock:
    def __init__(self): self.offset = 0.
    def __call__(self): return time.monotonic()+self.offset
    def advance(self, seconds): self.offset += seconds


class Evidence:
    def __init__(self, world, preview=None):
        self.ground_seen = np.zeros(world.w*world.h, bool)
        self.calls = []
        self.hits = []
        self.reject = False
    def observe(self, camera, pose, rotation, depth, stamp, elapsed, body):
        self.calls.append((depth.copy(), stamp, elapsed, body))
        if not self.reject:
            self.ground_seen[0] = bool(depth[0, 0] == 23.)
        return dict(accepted=not self.reject, obstacleHits=list(self.hits))
    def metrics(self): return dict(actualObservedArea=float(self.ground_seen.sum()))
    def public(self): return dict(groundSeen=self.ground_seen.astype(int).tolist(), metrics=self.metrics())


class Adapter:
    def __init__(self, world, port=41451, vehicle='', camera='0', control=False):
        self.world, self.vehicle = world, vehicle
        self.control = control
        self.pose = Pose(20., 20., .3, 0., -45.)
        self.camera_pose = self.pose
        self.calls, self.thread_ids = [], set()
        self.move_targets = []
        self.latest_rgb = SAMPLE_RGB
        self.latest_rgb_stamp = 1
        self.identity_report = dict(verified=True)
        self.airsim = NS(LandedState=NS(Landed=0, Flying=1))
        self.landed = True
        self.external_control = False
        self.landing_failure = False
        self.start_failure = False
        self.depth = 23.
        self.client = NS(isApiControlEnabled=lambda **kw:self.external_control or self.control,
                         getMultirotorState=lambda **kw:NS(landed_state=0 if self.landed else 1),
                         simGetCollisionInfo=lambda **kw:NS())
    def note(self, name):
        self.calls.append(name)
        self.thread_ids.add(threading.get_ident())
    def vehicle_pose(self):
        self.note('pose')
        self.last_pose_landed = self.landed
        return self.pose
    def capture(self):
        self.note('capture')
        self.latest_rgb_stamp += 1
        cam = Camera(8, 6, 89.)
        return self.camera_pose, cam, cam.rotation(self.camera_pose), np.full((6, 8), self.depth), self.latest_rgb_stamp
    def start_control(self, planner=None, takeoff_height=None, progress=None):
        self.note('start')
        self.control = True
        self.landed = False
        ground = self.world.ground[self.world.index(self.pose.position[:2])[1], self.world.index(self.pose.position[:2])[0]]
        self.pose = Pose(self.pose.x, self.pose.y, float(ground+takeoff_height), self.pose.yaw, self.pose.pitch)
        self.camera_pose = self.pose
        if self.start_failure:
            raise RuntimeError('startup failed after arming')
        return self.pose
    def hold(self): self.note('hold')
    def move(self, target, duration, timeout):
        self.note('move')
        assert timeout <= 2.
        self.move_targets.append(target)
        self.pose = self.camera_pose = target
    def land(self, progress=None):
        self.note('land')
        if self.landing_failure:
            raise RuntimeError('landing footprint not confirmed')
        self.control = False
        self.landed = True
        self.pose = self.camera_pose = Pose(self.pose.x, self.pose.y, .3, self.pose.yaw, self.pose.pitch)
        return dict(groundContact=True, disarmed=True, apiControl=False)
    def close(self): self.note('close')


def route_builder(**kwargs):
    p = kwargs['current']
    target = Pose(p.x+4., p.y, kwargs['options']['targetAltitude'], p.yaw, p.pitch)
    return dict(route=dict(frames=[dict(pose=p.public(), kind='start', time=0.),
                                  dict(pose=target.public(), kind='transit', time=2.),
                                  dict(pose=target.public(), kind='observe', time=3.),
                                  dict(pose=p.public(), kind='return', time=5.)],
                           visibleCells=list(range(100)), predictedCoveredArea=100.))


def saved_route_builder(**kwargs):
    result = route_builder(**kwargs)
    frames = result['route']['frames']
    frames.append(dict(pose=kwargs['current'].public(), kind='complete', time=5.))
    for index, frame in enumerate(frames):
        frame['sourceFrame'] = index
    result['routeExecution'] = dict(sourceId='preview-fixture', sourceHash='unchanged-fixture',
                                    estimatedDuration=8., requiredBudget=40.)
    return result


class ExplorationLiveTests(unittest.TestCase):
    def setUp(self):
        self.directory = tempfile.TemporaryDirectory()
        self.clock = Clock()
        self.world = World([0., 0., 80., 80.], 1., np.zeros((80, 80)),
                           np.zeros((80, 80)), np.ones((80, 80), bool),
                           metadata=dict(source='atlas', region='Scene2'))
        self.world.calibration_labels = np.ones((80, 80), np.uint8)
        self.sessions = []
    def tearDown(self):
        for session in self.sessions:
            if session._adapter:
                session._adapter.landing_failure = False
            if session._worker and session._worker.is_alive():
                session.disconnect()
                session._worker.join(5.)
        self.directory.cleanup()
    def session(self, builder=route_builder):
        folder = Path(self.directory.name)/str(len(self.sessions))
        session = ExplorationSession(self.world, route_builder=builder, adapter_factory=Adapter,
                    evidence_factory=Evidence, output_root=folder, lease_path=folder/'controller.lock',
                    clock=self.clock, capture_interval=.05)
        self.sessions.append(session)
        session.connect()
        self.wait(session, lambda s:s['status'] == 'readonly')
        return session
    def wait(self, session, predicate, seconds=5.):
        until = time.monotonic()+seconds
        while time.monotonic() < until:
            state = session.state()
            if predicate(state): return state
            time.sleep(.02)
        self.fail('Timed out: '+json.dumps(session.state(), default=str)[:1500])
    def start(self, session, **options):
        session.start(dict(height=20., budget=120., **options))
        return self.wait(session, lambda s:s['flightActive'] and s['status'] in ('running', 'planning'))

    def test_connect_is_observation_only_and_publishes_actual_intrinsics(self):
        session = self.session()
        state = session.state()
        self.assertFalse(state['flightActive'])
        self.assertNotIn('start', session._adapter.calls)
        self.assertNotIn('move', session._adapter.calls)
        self.assertEqual(state['scene'], 'Scene2')
        self.assertEqual(state['cameraSettings']['width'], 8)
        self.assertAlmostEqual(state['cameraSettings']['hfov'], 89.)
        self.assertEqual(session.camera()[0], SAMPLE_RGB)
        self.assertEqual(state['metrics']['actualObservedArea'], 1.)
        self.assertEqual(len(session._adapter.thread_ids), 1)

    def test_observation_reports_external_controller_without_interfering(self):
        session = self.session()
        session._adapter.external_control = True
        state = self.wait(session, lambda s:s.get('externalControllerActive') is True)
        self.assertFalse(state['controllerAvailable'])
        self.assertFalse(state['flightActive'])
        self.assertNotIn('start', session._adapter.calls)
        self.assertNotIn('move', session._adapter.calls)
        self.assertNotIn('land', session._adapter.calls)

    def depth_session(self, initial_depth=23.):
        # Use the real depth validation and a synchronous fake sensor so samples
        # from a background capture cannot hide a duplicate or empty frame.
        folder = Path(self.directory.name)/'depth-check'
        def adapter_factory(*args, **kwargs):
            adapter = Adapter(*args, **kwargs)
            adapter.depth = initial_depth
            return adapter
        session = ExplorationSession(self.world, route_builder=saved_route_builder,
                    adapter_factory=adapter_factory, output_root=folder, lease_path=folder/'controller.lock')
        session._command('connect', {})
        return session

    def test_raw_depth_heartbeat_does_not_credit_invalid_or_repeated_frames(self):
        session = self.depth_session(initial_depth=np.inf)
        initial = session.state()
        self.assertIsNotNone(initial['sensorTimestamp'])
        self.assertIsNone(initial['timestamp'])
        self.assertIsNone(initial['frameStamp'])
        self.assertEqual(initial['metrics']['frames'], 0)

        adapter = session._adapter
        adapter.depth = 23.
        with patch('coverage_mission.exploration_live.time.time', return_value=initial['sensorTimestamp']+1.):
            self.assertTrue(session._capture())
        valid = session.state()
        adapter.depth = np.inf
        with patch('coverage_mission.exploration_live.time.time', return_value=valid['sensorTimestamp']+1.):
            self.assertFalse(session._capture())
        invalid = session.state()
        self.assertGreater(invalid['sensorTimestamp'], valid['sensorTimestamp'])
        raw_stamp = adapter.latest_rgb_stamp
        self.assertEqual(invalid['sensorFrameStamp'], raw_stamp)
        for stamp in (raw_stamp, raw_stamp-1):
            with self.subTest(stamp=stamp):
                # The fake sensor increments this stamp once per capture.
                adapter.latest_rgb_stamp = stamp-1
                self.assertFalse(session._capture())
                current = session.state()
                self.assertEqual(current['sensorTimestamp'], invalid['sensorTimestamp'])
                self.assertEqual(current['sensorFrameStamp'], raw_stamp)
                self.assertEqual(current['timestamp'], valid['timestamp'])
                self.assertEqual(current['frameStamp'], valid['frameStamp'])
                self.assertEqual(current['metrics']['frames'], 1)

    def test_calibrated_start_waits_for_usable_scene_depth_before_planning(self):
        session = self.depth_session(initial_depth=np.inf)
        adapter = session._adapter
        adapter.pose = adapter.camera_pose = Pose(-10., 10., .3)
        session._capture()
        self.assertFalse(session.state()['insideScene'])

        def place():
            adapter.pose = adapter.camera_pose = Pose(20., 20., .3)

        with patch.object(session, '_prepare_scene_start', side_effect=place) as setup, \
             patch.object(session, '_launch_plan') as plan, \
             patch('coverage_mission.exploration_live.PREFLIGHT_FRAME_TIMEOUT', .2):
            with self.assertRaisesRegex(RuntimeError, 'no valid finite samples'):
                session._begin(dict(height=20., budget=120., executionMode='saved-route', prepareSceneStart=True))
        setup.assert_called_once()
        plan.assert_not_called()
        self.assertTrue(session.state()['insideScene'])
        self.assertEqual(session.state()['metrics']['frames'], 0)
        self.assertNotIn('start', adapter.calls)
        self.assertFalse(session._lease.path.exists())

    def test_replayed_depth_after_planning_cannot_arm(self):
        session = self.depth_session()
        with patch.object(session, '_launch_plan'):
            session._begin(dict(height=20., budget=120., executionMode='saved-route'))
        adapter = session._adapter
        old_stamp = session.state()['frameStamp']
        camera_pose, camera, rotation, depth, _ = adapter.capture()
        with patch.object(adapter, 'capture', return_value=(camera_pose, camera, rotation, depth, old_stamp)), \
             patch('coverage_mission.exploration_live.PREFLIGHT_FRAME_TIMEOUT', .2):
            with self.assertRaisesRegex(RuntimeError, 'Duplicate or regressing'):
                session._start_flight({})
        self.assertEqual(session.state()['frameStamp'], old_stamp)
        self.assertNotIn('start', adapter.calls)
        self.assertFalse(session._lease.path.exists())

    def test_rgb_keeps_its_own_clock_when_mission_evidence_freezes(self):
        session = self.depth_session()
        saved = session.state()
        session._evidence_frozen = True
        with patch('coverage_mission.exploration_live.time.time', return_value=saved['rgbTimestamp']+1):
            self.assertFalse(session._capture())
            state = session.state()
            self.assertEqual(state['frameStamp'], saved['frameStamp'])
            self.assertGreater(state['rgbFrameStamp'], saved['rgbFrameStamp'])
            image, metadata = session.camera()
            self.assertEqual(image, SAMPLE_RGB)
            self.assertTrue(metadata['fresh'])
        with patch('coverage_mission.exploration_live.time.time', return_value=state['rgbTimestamp']+8):
            session._adapter.latest_rgb_stamp -= 1  # the fake camera repeats the previous RGB stamp
            session._capture()
            self.assertEqual(session.state()['rgbTimestamp'], state['rgbTimestamp'])
            self.assertFalse(session.camera()[1]['fresh'])

    def test_unconfirmed_api_acquisition_preserves_lease_until_readback(self):
        session = self.depth_session()
        adapter = session._adapter
        adapter.control_acquisition_pending = True
        session._lease.acquire('test')
        session._failure(RuntimeError('API readback timed out'))
        self.assertEqual(session.state()['status'], 'ownership_unconfirmed')
        self.assertTrue(session._lease.path.exists())
        def unowned():
            adapter.control_acquisition_pending = False
            return False
        adapter.reconcile_control_acquisition = unowned
        session._command('stop', {})
        self.assertFalse(session._lease.path.exists())
        self.assertEqual(session.state()['status'], 'readonly')
        self.assertNotIn('land', adapter.calls)

    def test_preflight_accepts_advancing_valid_depth_after_a_queued_frame(self):
        session = self.depth_session()
        capture = session._adapter.capture
        old_stamp = session.state()['frameStamp']
        old_frame = (*capture()[:-1], old_stamp)
        queued = [old_frame]
        def next_frame():
            return queued.pop() if queued else capture()
        with patch.object(session._adapter, 'capture', side_effect=next_frame), \
             patch.object(session, '_launch_plan') as plan:
            session._begin(dict(height=20., budget=120., executionMode='saved-route'))
        plan.assert_called_once()
        self.assertGreater(session.state()['frameStamp'], old_stamp)
        self.assertEqual(session.state()['metrics']['frames'], 1)

    def test_repeated_disconnect_after_worker_exit_preserves_history(self):
        session = self.session()
        session._update(runId='previous-run', routeExecution=dict(sourceId='saved-purple'),
                        landing=dict(groundContact=True, disarmed=True, apiControl=False))
        session.disconnect()
        session._worker.join(5.)
        before = session.state()
        self.assertFalse(before['workerActive'])
        calls = list(session._adapter.calls)
        self.assertEqual(session.disconnect(), before)
        self.assertEqual(session._adapter.calls, calls)
        self.assertNotIn('start', calls)
        self.assertNotIn('move', calls)
        # Idempotency applies only to disconnect, never to flight commands.
        with self.assertRaisesRegex(ValueError, 'Connect the exploration session first'):
            session.start(dict(height=20., budget=120.))

    def test_repeated_disconnect_cannot_mask_retained_aircraft_control(self):
        session = self.session()
        session.disconnect()
        session._worker.join(5.)
        session._adapter.control = True
        try:
            with self.assertRaisesRegex(ValueError, 'Connect the exploration session first'):
                session.disconnect()
        finally:
            session._adapter.control = False

    def test_saved_route_preserves_return_frames_and_finishes_without_replanning(self):
        calls = []
        def builder(**kwargs):
            calls.append(kwargs)
            return saved_route_builder(**kwargs)
        session = self.session(builder)
        self.start(session, executionMode='saved-route')
        session.pause()
        self.wait(session, lambda s:s['status'] == 'paused')
        self.clock.advance(31.)
        session.resume()
        state = self.wait(session, lambda s:s['status'] == 'complete')
        self.assertEqual(len(calls), 1)
        self.assertEqual(state['stopReason'], 'saved-route-complete')
        self.assertEqual(state['executionMode'], 'saved-route')
        self.assertEqual(state['routeExecution']['sourceHash'], 'unchanged-fixture')
        self.assertEqual(state['routeExecution']['completedFrames'], 5)
        self.assertEqual(state['routeExecution']['status'], 'completed')
        self.assertEqual([frame['kind'] for frame in session._frames], ['start', 'transit', 'observe', 'return', 'complete'])
        self.assertTrue(any(point.x >= 24. for point in session._adapter.move_targets))
        self.assertAlmostEqual(session._adapter.move_targets[-1].x, 20., delta=.65)

    def test_collision_in_survey_and_return_lands_and_archives_interrupted_route(self):
        session = self.session(saved_route_builder)
        adapter = session._adapter
        move = adapter.move
        phases = []

        def report_collision(*args):
            phases.append(session._phase)
            if session._phase == 'running':
                move(*args)
            raise RuntimeError('AirSim collision detected')

        adapter.move = report_collision
        session.start(dict(height=20., budget=120., executionMode='saved-route'))
        end = self.wait(session, lambda s: s['status'] == 'complete' and not s['workerActive'])
        self.assertEqual(phases, ['running', 'returning'])
        self.assertEqual(end['executionError'], 'AirSim collision detected')
        self.assertEqual(end['returnError'], end['executionError'])
        route = end['routeExecution']
        self.assertEqual(route['status'], 'interrupted')
        self.assertLess(route['completedFrames'], route['totalFrames'])
        self.assertFalse(end['connected'] or end['flightActive'] or session._lease.path.exists())
        self.assertTrue(end['landing']['groundContact'] and end['landing']['disarmed'])
        self.assertIs(end['landing']['apiControl'], False)
        self.assertEqual(adapter.calls[adapter.calls.index('land'):], ['land', 'close'])
        archive = json.loads(Path(end['record']).read_text(encoding='utf-8'))
        for key in ('stopReason', 'executionError', 'returnError', 'routeExecution', 'landing', 'connected', 'workerActive'):
            self.assertEqual(archive[key], end[key], key)

    def test_collision_with_failed_hold_keeps_worker_until_landing_confirmed(self):
        session = self.session(saved_route_builder)
        adapter = session._adapter
        adapter.landing_failure = True
        adapter.move = Mock(side_effect=RuntimeError('AirSim collision detected'))
        hold = adapter.hold

        def fail_recovery_hold():
            if adapter.move.called:
                raise RuntimeError('Hold pose unavailable')
            hold()

        adapter.hold = fail_recovery_hold
        session.start(dict(height=20., budget=120., executionMode='saved-route'))
        failed = self.wait(session, lambda s: s['status'] == 'landing_failed' and s['record'])
        self.assertEqual(failed['stopReason'], 'execution-error')
        self.assertEqual(failed['routeExecution']['status'], 'interrupted')
        self.assertEqual(failed['executionError'], 'AirSim collision detected')
        self.assertEqual(failed['returnError'], 'Hold pose unavailable')
        self.assertFalse(failed['landing']['confirmed'])
        self.assertTrue(failed['flightActive'] and failed['workerActive'] and session._lease.path.exists())
        self.assertNotIn('close', adapter.calls)

        adapter.landing_failure = False
        session.stop()
        end = self.wait(session, lambda s: s['status'] == 'complete' and not s['workerActive'])
        adapter.move.assert_called_once()
        self.assertTrue(end['landing']['groundContact'] and end['landing']['disarmed'])
        self.assertIs(end['landing']['apiControl'], False)
        self.assertFalse(end['connected'] or end['flightActive'] or session._lease.path.exists())
        self.assertEqual(end['routeExecution']['status'], 'interrupted')

    def test_saved_route_insufficient_budget_refuses_before_arming(self):
        def builder(**kwargs):
            result = saved_route_builder(**kwargs)
            result['routeExecution']['requiredBudget'] = 180.
            return result
        session = self.session(builder)
        session.start(dict(height=20., budget=120., executionMode='saved-route'))
        state = self.wait(session, lambda s:s['status'] == 'error')
        self.assertIn('at least 180.0 s', state['error'])
        self.assertNotIn('start', session._adapter.calls)
        self.assertTrue(state['connected'] and state['workerActive'])
        self.assertFalse(session._lease.path.exists())

    def test_saved_route_missing_source_identity_refuses_before_arming(self):
        session = self.session(route_builder)
        session.start(dict(height=20., budget=120., executionMode='saved-route'))
        state = self.wait(session, lambda s:s['status'] == 'error')
        self.assertIn('source identity', state['error'])
        self.assertNotIn('start', session._adapter.calls)

    def test_saved_route_still_reserves_return_time_and_reports_incomplete_execution(self):
        session = self.session(saved_route_builder)
        self.start(session, executionMode='saved-route')
        session.pause()
        self.wait(session, lambda s:s['status'] == 'paused')
        self.clock.advance(105.)
        state = self.wait(session, lambda s:s['status'] == 'complete')
        self.assertEqual(state['stopReason'], 'return-reserve')
        self.assertEqual(state['routeExecution']['status'], 'interrupted')
        self.assertLess(state['routeExecution']['completedFrames'], state['routeExecution']['totalFrames'])
        self.assertEqual(state['planRevision'], 1)

    def test_saved_route_obstacle_stops_without_replacement_plan(self):
        session, _ = self.navigation_session()
        session._options['executionMode'] = 'saved-route'
        session._snapshot['routeExecution'] = dict(sourceId='preview-fixture', sourceHash='unchanged-fixture')
        self.add_height(session, 40.5, 20.5)
        self.assertEqual(session._phase, 'returning')
        self.assertEqual(session.state()['stopReason'], 'saved-route-blocked')
        self.assertEqual(session.state()['routeExecution']['status'], 'interrupted')
        session._launch_plan.assert_not_called()

    def test_saved_route_updated_obstacle_during_preflight_never_replans_or_arms(self):
        session, route = self.navigation_session()
        session._options.update(executionMode='saved-route', budget=120.)
        self.pending_plan(session, route)
        session._plan_task['initial'] = True
        # Replace queued dynamic result with the explicit immutable source.
        session._plans.get_nowait()
        session._plans.put((1, dict(route=route, routeExecution=dict(
            sourceId='preview-fixture', sourceHash='unchanged-fixture', estimatedDuration=10., requiredBudget=40.)), None))
        self.add_height(session, 40.5, 20.5)
        with self.assertRaisesRegex(ValueError, 'segment'):
            session._poll_plan()
        session._launch_plan.assert_not_called()
        self.assertEqual(session.state()['planRevision'], 0)

    def test_ground_refusal_records_requested_budget_and_route_before_arming(self):
        from .saved_route import SavedRouteBuilder
        preview = dict(id='purple-preview', layers=[dict(height=20., route=dict(frames=[]))])
        builder = SavedRouteBuilder(preview)
        session = self.session(builder)
        self.assertIsNone(session.state()['groundWarning'])
        session.console_publisher = Mock()
        self.world.surface[20, 20] = 1.
        session.start(dict(height=20., budget=1800., executionMode='saved-route'))
        state = self.wait(session, lambda s: s['status'] == 'error' and not s['workerActive'])
        record = json.loads(Path(state['record']).read_text(encoding='utf-8'))
        self.assertEqual(record['budget'], 1800.)
        self.assertEqual(record['settings']['clearance'], 3.)
        self.assertEqual(record['requestedRoute'], builder.source_identity)
        self.assertIn('1.00', record['error'])
        self.assertIsNone(record['preflight'])
        self.assertNotIn('start', session._adapter.calls)
        self.assertEqual(record['stopReason'], 'takeoff-ground-refused')
        self.assertTrue(record['takeoffRefusal']['obstacleConflict'])
        self.assertFalse(record['takeoffRefusal']['poseMismatch'])
        for key in ('connected', 'workerActive', 'flightActive', 'controlAcquisitionPending'):
            self.assertIs(record[key], False, key)
        self.assertFalse(session.camera()[1]['fresh'])
        self.assertFalse(session._lease.path.exists())
        self.assertEqual(session._adapter.calls[-1], 'close')
        self.assertEqual(session.disconnect(), state)
        session.console_publisher.finish.assert_called_once()

    def test_parked_obstacle_blocks_all_height_layers_across_camera_sessions(self):
        self.world.ground[:] = .19
        self.world.surface[20, 22] = 14.
        for _ in range(2):
            session = self.session(saved_route_builder)
            state = session.state()
            self.assertEqual(state['status'], 'readonly')
            self.assertTrue(state['vehicleLanded'] and session.camera()[1]['fresh'])
            self.assertEqual(state['groundWarning']['obstacleUpper'], 20.)
            self.assertAlmostEqual(state['groundWarning']['groundHeight'], .19)
            self.assertIsNone(session.state(clearance=1.)['groundWarning'])
            session._adapter.client.simGetCollisionInfo = Mock()
            for height in (20, 30, 50):
                with self.assertRaisesRegex(ValueError, '20.00'):
                    session.start(dict(height=height, clearance=3., executionMode='saved-route'))
            self.assertIsNone(session.state().get('runId'))
            self.assertFalse(session._lease.path.exists())
            self.assertFalse({'start', 'move', 'hold', 'land'}.intersection(session._adapter.calls))
            session._adapter.client.simGetCollisionInfo.assert_not_called()
            session.disconnect()
            session._worker.join(5.)
            self.assertFalse(session.state()['connected'] or session.state()['workerActive'])

    def test_preflight_plans_before_arm_and_uses_actual_start_and_camera(self):
        entered, release = threading.Event(), threading.Event()
        arguments = []
        def builder(**kw):
            arguments.append(kw)
            entered.set()
            release.wait(3.)
            return route_builder(**kw)
        session = self.session(builder)
        session.start(dict(height=20., budget=120.))
        self.assertTrue(entered.wait(2.))
        self.assertNotIn('start', session._adapter.calls)
        self.assertEqual(arguments[0]['current'].position.tolist(), [20., 20., 20.])
        self.assertEqual(arguments[0]['camera'].width, 8)
        self.assertTrue(arguments[0]['seen'][0])
        self.assertEqual(arguments[0]['navigation'].metadata['obstacleHeightMargin'], 6.)
        self.assertEqual(session.state()['elapsed'], 0.)
        release.set()
        self.wait(session, lambda s:s['flightActive'])

    def test_stop_interrupts_pending_preflight_without_arming(self):
        entered, release = threading.Event(), threading.Event()
        def builder(**kw):
            entered.set(); release.wait(4.); return route_builder(**kw)
        session = self.session(builder)
        session.start(dict(height=20., budget=120.))
        self.assertTrue(entered.wait(2.))
        session.stop()
        self.wait(session, lambda s:s['status'] == 'readonly')
        release.set()
        time.sleep(.15)
        self.assertNotIn('start', session._adapter.calls)

    def test_explicit_start_execute_new_route_stop_returns_and_lands(self):
        session = self.session()
        self.start(session)
        self.wait(session, lambda s:len(s['trail']) > 1)
        self.assertLess(session.state()['metrics']['actualObservedArea'], 100.)
        self.assertFalse(session._adapter.depth_guard_enabled)
        session.stop()
        state = self.wait(session, lambda s:s['status'] == 'complete')
        self.assertFalse(state['flightActive'])
        self.assertTrue(state['landing']['disarmed'])
        self.assertAlmostEqual(session._adapter.pose.x, 20., delta=1.)
        self.assertFalse(session._lease.path.exists())
        self.assertEqual(len(session._adapter.thread_ids), 1)
        state = self.wait(session, lambda s:bool(s.get('record')))
        self.assertTrue(Path(state['record']).exists())

    def test_pause_holds_but_budget_and_observations_continue(self):
        session = self.session()
        self.start(session)
        session.pause()
        state = self.wait(session, lambda s:s['status'] == 'paused')
        count = len(session._evidence.calls)
        before = state['elapsed']
        self.clock.advance(8.)
        self.wait(session, lambda s:len(session._evidence.calls) > count)
        self.assertGreater(session.state()['elapsed'], before+7.)
        session.resume()
        self.wait(session, lambda s:s['status'] in ('running', 'planning'))

    def test_real_budget_exhaustion_forces_return_even_when_paused(self):
        session = self.session()
        self.start(session)
        session.pause()
        self.wait(session, lambda s:s['status'] == 'paused')
        self.clock.advance(105.)
        state = self.wait(session, lambda s:s['status'] == 'complete')
        self.assertIn('return-reserve', state['reason'])
        self.assertGreaterEqual(state['elapsed'], 105.)

    def test_landing_failure_keeps_flight_lease_and_can_retry(self):
        session = self.session()
        self.start(session)
        session._adapter.landing_failure = True
        session.stop()
        state = self.wait(session, lambda s:s['status'] == 'landing_failed')
        self.assertTrue(state['flightActive'])
        self.assertTrue(session._lease.path.exists())
        self.assertNotIn('close', session._adapter.calls)
        session._adapter.landing_failure = False
        session.stop()
        self.wait(session, lambda s:s['status'] == 'complete')
        self.assertFalse(session._lease.path.exists())

    def test_existing_api_owner_is_not_consumed_or_replaced(self):
        session = self.session()
        session._adapter.external_control = True
        session.start(dict(height=20., budget=120.))
        state = self.wait(session, lambda s:s['status'] == 'error')
        self.assertIn('handoff', state['error'])
        self.assertNotIn('start', session._adapter.calls)

    def test_invalid_live_budget_and_outside_roi_fail_before_control(self):
        session = self.session()
        session.start(dict(height=20., budget=10.))
        state = self.wait(session, lambda s:s['status'] == 'error')
        self.assertIn('budget', state['error'])
        session._adapter.pose = Pose(-10., 20., .3)
        session.start(dict(height=20., budget=120.))
        self.wait(session, lambda s:s['status'] == 'error' and 'outside' in s['error'])
        self.assertNotIn('start', session._adapter.calls)

    def test_outside_scene_saved_route_uses_verified_start_before_collecting_flight_evidence(self):
        entry = Pose(20., 20., 20.)
        builder = Mock(side_effect=saved_route_builder)
        builder.source = dict(frames=[dict(kind='start', pose=entry.public()),
                                      dict(kind='observe', pose=Pose(24., 20., 20.).public())])
        session = self.session(builder)
        near = dict(region='Scene2', taskId='66', initialNED=[21., 22., -20., 0., 0., 0.])
        far = dict(region='Scene2', taskId='67', initialNED=[60., 65., -20., 0., 0., 0.])
        ground = Pose(22., 21., .3)

        def place(adapter, planner, start, height, **kwargs):
            self.assertTrue(adapter.landed)
            self.assertFalse(adapter.control)
            self.assertTrue(session._lease.path.exists())
            self.assertEqual(start, near)
            self.assertEqual(height, 20.)
            adapter.pose = adapter.camera_pose = ground
            return dict(status='ready', actualGroundENU=ground.position.tolist(), taskId=start['taskId'],
                        setupOnly=True, excludedFromFlightTrajectory=True, excludedFromCoverage=True)

        with patch('coverage_mission.search_targets.scene_dataset_starts', return_value=[far, near]), \
             patch('coverage_mission.scene_start.prepare_dataset_start', side_effect=place) as setup:
            self.assertIs(session.state()['insideScene'], True)
            session._adapter.pose = session._adapter.camera_pose = Pose(-10., 10., .3)
            self.wait(session, lambda s:s.get('insideScene') is False)
            setup.assert_not_called()
            self.start(session, executionMode='saved-route', prepareSceneStart=True)
            final = self.wait(session, lambda s:s['status'] == 'complete')
        setup.assert_called_once()
        self.assertEqual(final['stopReason'], 'saved-route-complete')
        self.assertEqual(final['preflight']['actualStart'], ground.public())
        self.assertTrue(final['insideScene'])
        self.assertTrue(final['trail'])
        self.assertTrue(all(point['position'][0] >= 0. for point in final['trail']))
        self.assertTrue(all(call[-1].x >= 0. for call in session._evidence.calls))

    def test_saved_route_scene_setup_requires_explicit_opt_in_landed_and_released(self):
        cases = [
            ('no opt-in', 'saved-route', {}, True, False, 'outside'),
            ('non-boolean opt-in', 'saved-route', dict(prepareSceneStart='true'), True, False, 'outside'),
            ('dynamic', 'dynamic', dict(prepareSceneStart=True), True, False, 'outside'),
            ('airborne', 'saved-route', dict(prepareSceneStart=True), False, False, 'landed'),
            ('external controller', 'saved-route', dict(prepareSceneStart=True), True, True, 'controller owns'),
        ]
        with patch('coverage_mission.scene_start.prepare_dataset_start') as setup:
            for label, mode, extra, landed, controlled, reason in cases:
                with self.subTest(label=label):
                    session = self.session(saved_route_builder)
                    adapter = session._adapter
                    adapter.pose = adapter.camera_pose = Pose(-10., 20., .3 if landed else 20.)
                    adapter.landed, adapter.external_control = landed, controlled
                    self.wait(session, lambda s:s.get('insideScene') is False)
                    session.start(dict(height=20., budget=120., executionMode=mode, **extra))
                    state = self.wait(session, lambda s:s['status'] == 'error')
                    self.assertIn(reason, state['error'])
                    setup.assert_not_called()
                    self.assertNotIn('start', adapter.calls)
                    self.assertNotIn('move', adapter.calls)
                    self.assertFalse(session._lease.path.exists())

    def test_saved_route_inside_scene_preserves_actual_start_even_when_setup_allowed(self):
        session = self.session(saved_route_builder)
        actual = session._adapter.pose.public()
        with patch('coverage_mission.scene_start.prepare_dataset_start') as setup:
            state = self.start(session, executionMode='saved-route', prepareSceneStart=True)
        self.assertEqual(state['preflight']['actualStart'], actual)
        setup.assert_not_called()

    def test_explicit_parked_setup_uses_nearby_ground_for_both_flight_modes(self):
        self.world.surface[20, 22] = 14.
        for mode, builder in (('saved-route', saved_route_builder), ('dynamic', route_builder)):
            with self.subTest(mode=mode):
                session = self.session(builder)
                parked = session._adapter.pose
                prepared = Pose(14.5, 20.5, .3, 0., -45.)

                def place(adapter, planner, start, height, **kwargs):
                    self.assertTrue(session._lease.path.exists() and adapter.landed)
                    self.assertFalse(adapter.control)
                    self.assertEqual(start['initialNED'][:3], [parked.y, parked.x, -parked.z])
                    self.assertEqual(start['setupReason'], 'blocked-takeoff-column')
                    adapter.pose = adapter.camera_pose = prepared
                    return dict(status='ready', actualGroundENU=prepared.position.tolist(),
                                excludedFromCoverage=True, simTimestamp=adapter.latest_rgb_stamp)

                with patch('coverage_mission.scene_start.prepare_dataset_start', side_effect=place) as setup:
                    self.assertTrue(session.state()['groundWarning']['obstacleConflict'])
                    self.assertFalse(session._adapter.control)
                    with self.assertRaisesRegex(ValueError, '起飞前地面校验'):
                        session.start(dict(height=20., prepareSceneStart='true', executionMode=mode))
                    setup.assert_not_called()
                    session.start(dict(height=20., budget=120., executionMode=mode, prepareSceneStart=True))
                    state = self.wait(session, lambda s:s.get('preflight') is not None)
                    self.assertEqual(state['preflight']['actualStart'], prepared.public())
                    self.assertTrue(state['preflight']['teleportUsed'] and state['sceneSetup']['excludedFromCoverage'])
                    self.assertEqual(session._evidence.calls[0][-1], prepared)
                    setup.assert_called_once()
                session.stop()
                self.wait(session, lambda s:not s['flightActive'] and s['status'] in ('complete','readonly','error','disconnected'))

    def test_failed_readonly_connection_or_camera_closes_worker_without_flight(self):
        session = self.session()
        session._adapter.capture = Mock(side_effect=TimeoutError('Request timed out'))
        failed = self.wait(session, lambda s:s['status'] == 'error' and not s['workerActive'])
        self.assertFalse(failed['connected'] or failed['flightActive'])
        self.assertIn('Request timed out', failed['error'])
        self.assertEqual(session._adapter.calls[-1], 'close')

        session._adapter_factory = Mock(side_effect=TimeoutError('Connection timed out'))
        session.connect()
        failed = self.wait(session, lambda s:s['status'] == 'error' and not s['workerActive'])
        self.assertFalse(failed['connected'] or failed['flightActive'])
        self.assertIn('Connection timed out', failed['error'])
        self.assertIsNone(failed.get('runId'))
        self.assertFalse(session._lease.path.exists())

    def test_timeout_identifies_only_distinct_local_air_sim_listeners(self):
        session = self.session()
        error = TimeoutError('Request timed out')
        rows = (b'TCP 0.0.0.0:41451 0.0.0.0:0 LISTENING 36104\n'
                b'TCP 127.0.0.1:41451 0.0.0.0:0 LISTENING 36104\n'
                b'TCP 0.0.0.0:41452 0.0.0.0:0 LISTENING 48508\n'
                b'TCP 127.0.0.1:41451 127.0.0.1:12345 ESTABLISHED 48508\n')
        with patch('coverage_mission.exploration_live.os.name', 'nt'), \
                patch('coverage_mission.exploration_live.subprocess.run') as netstat:
            netstat.return_value.stdout = rows
            self.assertIs(session._connect_error(error), error)
            netstat.return_value.stdout += b'TCP 0.0.0.0:41451 0.0.0.0:0 LISTENING 48508\n'
            diagnosed = str(session._connect_error(error))
            for value in ('41451', '36104', '48508'):
                self.assertIn(value, diagnosed)

    def test_startup_exception_after_control_still_lands(self):
        session = self.session()
        session._adapter.start_failure = True
        session.start(dict(height=20., budget=120.))
        state = self.wait(session, lambda s:s['status'] == 'complete')
        self.assertIn('startup failed', state['error'])
        self.assertFalse(session._lease.path.exists())
        self.assertIn('land', session._adapter.calls)

    def test_navigation_overlay_requires_two_frames_and_never_changes_G_or_H(self):
        session = self.session()
        self.start(session)
        session.pause()
        self.wait(session, lambda s:s['status'] == 'paused')
        original = self.world.surface.copy()
        revision = session.state()['planRevision']
        holds = session._adapter.calls.count('hold')
        cell = 40*self.world.w+40
        # Actual hits are far from the aircraft and above existing safe H.
        session._evidence.hits = [dict(cellId=cell, x=40.5, y=40.5, z=12.)]
        self.wait(session, lambda s:s.get('obstacleRevision', 0) > 0)
        self.assertGreaterEqual(session._planner.navigation.surface[40, 40], 12.)
        self.assertTrue(np.array_equal(self.world.surface, original))
        self.assertEqual(session._evidence.ground_seen.sum(), 1)
        self.assertEqual(session.state()['planRevision'], revision)
        self.assertEqual(session._adapter.calls.count('hold'), holds)

    def navigation_session(self):
        """Synchronous mock fixture for navigation invalidation, without RPC."""
        session = ExplorationSession(self.world, route_builder=route_builder)
        session._body = session._camera_pose = Pose(20., 20., 20., 0., -45.)
        session._camera = Camera()
        session._home = session._body
        session._adapter = NS(control=True, hold=Mock())
        session._options = dict(targetAltitude=20., planningTimeout=90.)
        session._planner = Planner(self.world, session._camera, Config(), session._home)
        session._planner.navigation = World(list(self.world.bounds), 1., self.world.surface.copy(),
                                             self.world.ground.copy(), self.world.target.copy())
        session._phase = 'running'
        route = dict(frames=[dict(pose=session._body.public(), kind='start', time=0.),
                            dict(pose=Pose(60., 20., 20., 0., -45.).public(), kind='transit', time=20.)])
        session._frames = session._validated_frames(route, session._body.position)
        session._launch_plan = Mock()
        return session, route

    def add_height(self, session, x, y, stamp=1):
        hit = [dict(x=x, y=y, z=25., cellId=int(y)*80+int(x))]
        session._update_obstacles(hit, stamp, session._body)
        session._update_obstacles(hit, stamp+1, session._body)

    def test_only_an_obstacle_crossing_remaining_route_triggers_immediate_replan(self):
        session, _ = self.navigation_session()
        self.add_height(session, 40.5, 40.5)
        self.assertEqual(session._obstacle_revision, 1)
        session._adapter.hold.assert_not_called()
        session._launch_plan.assert_not_called()
        self.add_height(session, 40.5, 20.5, 3)
        self.assertEqual(session._obstacle_revision, 2)
        session._adapter.hold.assert_called_once()
        session._launch_plan.assert_called_once()
        self.assertEqual(session._frames, [])

    def test_return_route_is_rebuilt_only_if_its_remaining_segments_are_unsafe(self):
        session, _ = self.navigation_session()
        session._phase = 'returning'
        session._return_path = [[20., 20., 20.], [60., 20., 20.]]
        session._return_index = 1
        self.add_height(session, 40.5, 40.5)
        self.assertIsNotNone(session._return_path)
        session._adapter.hold.assert_not_called()
        self.add_height(session, 40.5, 20.5, 3)
        self.assertIsNone(session._return_path)
        session._adapter.hold.assert_called_once()

    def pending_plan(self, session, route):
        session._phase = 'planning'
        session._generation = 1
        session._plan_task = dict(generation=1, started=session._clock(), initial=False,
                                  current=session._body, navigationRevision=0)
        session._plans.put((1, dict(route=route), None))

    def test_off_route_updates_do_not_restart_pending_planning_or_reject_safe_result(self):
        session, route = self.navigation_session()
        self.pending_plan(session, route)
        self.add_height(session, 40.5, 40.5)
        self.assertEqual(session._plan_task['generation'], 1)
        session._launch_plan.assert_not_called()
        session._poll_plan()
        session._launch_plan.assert_not_called()
        self.assertEqual(session.state()['planRevision'], 1)
        self.assertEqual(session._phase, 'running')

    def test_obstacle_arriving_during_planning_checks_interior_segments_before_acceptance(self):
        session, route = self.navigation_session()
        self.pending_plan(session, route)
        self.add_height(session, 40.5, 20.5)
        # Endpoints still clear; only a full segment check detects this obstacle.
        self.assertTrue(session._planner.safe_segment([60., 20., 20.], [60., 20., 20.], 1.))
        self.assertEqual(session._plan_task['generation'], 1)
        session._launch_plan.assert_not_called()
        session._poll_plan()
        session._launch_plan.assert_called_once()
        self.assertEqual(session.state()['planRevision'], 0)
        self.assertIsNone(session.state()['error'])

    def test_controller_lease_is_exclusive_and_token_checked(self):
        path = Path(self.directory.name)/'lease'
        a, b = ControllerLease(path), ControllerLease(path)
        a.acquire('one')
        with self.assertRaises(RuntimeError): b.acquire('two')
        a.release()
        b.acquire('two')
        b.release()

    def test_online_planning_does_not_block_stop_or_count_predictions_as_evidence(self):
        online, release = threading.Event(), threading.Event()
        calls = []
        def builder(**kw):
            calls.append(kw)
            if len(calls) > 1:
                online.set(); release.wait(4.)
            return route_builder(**kw)
        session = self.session(builder)
        self.start(session)
        self.clock.advance(31.)
        self.assertTrue(online.wait(2.))
        self.assertLess(calls[-1]['budget_remaining'], 90.)
        session.stop()
        state = self.wait(session, lambda s:s['status'] == 'complete')
        release.set()
        self.assertEqual(state['metrics']['actualObservedArea'], 1.)
        self.assertIn('land', session._adapter.calls)

    def test_online_planning_timeout_lands_and_closes_camera_before_archiving_once(self):
        online, release = threading.Event(), threading.Event()
        def builder(**kwargs):
            if kwargs['seen'].any() and session._started is not None:
                online.set()
                release.wait(4.)
            return route_builder(**kwargs)
        session = self.session(builder)
        self.start(session, planningTimeout=5.)
        session.console_publisher = Mock()
        try:
            self.clock.advance(31.)
            self.assertTrue(online.wait(2.))
            self.clock.advance(6.)
            end = self.wait(session, lambda s:s['status'] == 'complete' and not s['workerActive'])
        finally:
            release.set()
        self.assertFalse(end['connected'] or end['flightActive'])
        self.assertIsNone(end['commandPending'])
        self.assertEqual(end['executionError'], 'Prediction planning exceeded its bounded time allowance')
        self.assertEqual(end['stopReason'], 'execution-error')
        self.assertTrue(end['landing']['groundContact'] and end['landing']['disarmed'])
        self.assertIs(end['landing']['apiControl'], False)
        self.assertEqual(session._adapter.calls[session._adapter.calls.index('land'):], ['land', 'close'])
        self.assertFalse(session.camera()[1]['fresh'])
        session.console_publisher.finish.assert_called_once()
        recorded = json.loads(Path(end['record']).read_text(encoding='utf-8'))
        for key in ('runId', 'status', 'connected', 'workerActive', 'flightActive', 'executionError', 'landing', 'evidence'):
            self.assertEqual(recorded[key], end[key], key)

    def test_record_failure_does_not_skip_landing(self):
        session = self.session()
        self.start(session)
        file = Path(self.directory.name)/'not-a-directory'
        file.write_text('fixture', encoding='utf-8')
        session.output_root = file
        session.stop()
        state = self.wait(session, lambda s:s['status'] == 'complete' and bool(s['recordingErrors']))
        self.assertFalse(state['flightActive'])
        self.assertTrue(state['landing']['disarmed'])

    def test_common_datum_height_is_converted_to_local_ground_height(self):
        self.world.ground[:] = 4.
        self.world.surface[:] = 4.
        self.world.ground[17:24, 17:24] = 6.
        self.world.surface[17:24, 17:24] = 6.
        session = self.session()
        session._adapter.pose = session._adapter.camera_pose = Pose(20., 20., 6.3, 0., -45.)
        self.start(session)
        state = session.state()
        self.assertEqual(state['settings']['targetAltitude'], 24.)
        self.assertEqual(state['preflight']['localTakeoffHeight'], 18.)
        self.assertAlmostEqual(state['home']['z'], 24.)

    def test_landing_time_and_later_observer_frames_do_not_change_finished_metrics(self):
        session = self.session()
        self.start(session)
        original_land = session._adapter.land
        def slow_land(**kwargs):
            kwargs['progress']('Landing hover and descent')
            self.clock.advance(35.)
            return original_land(**kwargs)
        session._adapter.land = slow_land
        session.stop()
        state = self.wait(session, lambda s:s['status'] == 'complete')
        self.assertLess(state['elapsed'], 10.)
        self.assertEqual(state['reason'], 'user-stop')
        self.assertEqual(state['stopReason'], 'user-stop')
        self.assertIn('API 控制权释放', state['landingProgress'])
        observations = len(session._evidence.calls)
        self.clock.advance(3.)
        time.sleep(.15)
        self.assertEqual(len(session._evidence.calls), observations)
        self.assertEqual(session.state()['elapsed'], state['elapsed'])

    def test_stop_and_disconnect_during_landing_share_one_cleanup(self):
        session = self.session()
        self.start(session)
        entered, release = threading.Event(), threading.Event()
        original = session._adapter.land
        def wait_for_release(**kwargs):
            entered.set()
            release.wait(4.)
            return original(**kwargs)
        session._adapter.land = wait_for_release
        session.stop()
        try:
            self.assertTrue(entered.wait(3.))
            session.stop()
            session.disconnect()
        finally:
            release.set()
        session._worker.join(5.)
        self.assertFalse(session._worker.is_alive())
        self.assertEqual(session.state()['status'], 'disconnected')
        self.assertTrue(session.state()['landing']['disarmed'])
        self.assertEqual(session._adapter.calls.count('land'), 1)

    def test_restarted_flight_has_fresh_evidence_and_a_separate_record(self):
        session = self.session()
        self.start(session)
        self.clock.advance(10.)
        session.stop()
        self.wait(session, lambda s:s['status'] == 'complete')
        old_record = self.wait(session, lambda s:bool(s.get('record')))['record']
        old_evidence = session._evidence
        old_evidence.ground_seen[42] = True
        old_id = session.state()['runId']
        self.wait(session, lambda s:not s['workerActive'])
        with self.assertRaisesRegex(ValueError, 'Connect the exploration session first'):
            session.start(dict(height=20., budget=120.))
        session = self.session()
        self.start(session)
        self.assertIsNot(session._evidence, old_evidence)
        self.assertFalse(session._evidence.ground_seen[42])
        self.assertNotEqual(session.state()['runId'], old_id)
        times = [call[2] for call in session._evidence.calls]
        self.assertEqual(times, sorted(times))
        self.assertLess(session.state()['elapsed'], 5.)
        session.stop()
        state = self.wait(session, lambda s:s['status'] == 'complete' and bool(s.get('record')))
        self.assertNotEqual(state['record'], old_record)
        self.assertTrue(Path(old_record).exists())

    def test_legacy_adapter_start_checks_exact_exploration_lease_token(self):
        from .airsim_adapter import AirSimAdapter
        path = Path(self.directory.name)/'guard.lock'
        lease = ControllerLease(path)
        token = lease.acquire('fixture')
        adapter = AirSimAdapter.__new__(AirSimAdapter)
        adapter.control = False
        adapter._on_thread = lambda: (_ for _ in ()).throw(RuntimeError('guard passed'))
        with patch('coverage_mission.exploration_live.CONTROLLER_LOCK', path):
            with self.assertRaisesRegex(RuntimeError, 'owns the local controller lease'):
                adapter.start_control()
            adapter.exploration_controller_token = token
            with self.assertRaisesRegex(RuntimeError, 'guard passed'):
                adapter.start_control()
        lease.release()

    def test_stop_during_final_preflight_capture_never_arms(self):
        session = self.session()
        entered, release = threading.Event(), threading.Event()
        original_start = session._start_flight
        original_capture = session._adapter.capture
        def blocked_capture():
            entered.set()
            release.wait(3.)
            return original_capture()
        def final_start(task):
            session._adapter.capture = blocked_capture
            return original_start(task)
        session._start_flight = final_start
        session.start(dict(height=20., budget=120.))
        self.assertTrue(entered.wait(2.))
        session.stop()
        release.set()
        self.wait(session, lambda s:s['status'] == 'readonly')
        self.assertNotIn('start', session._adapter.calls)
        self.assertFalse(session._lease.path.exists())

    def test_state_reports_control_ownership_during_blocking_takeoff(self):
        session = self.session()
        entered, release = threading.Event(), threading.Event()
        original_start = session._adapter.start_control
        def taking_off(**kwargs):
            ready = original_start(**kwargs)
            entered.set()
            release.wait(3.)
            return ready
        session._adapter.start_control = taking_off
        session.start(dict(height=20., budget=120.))
        self.assertTrue(entered.wait(2.))
        try:
            state = session.state()
            self.assertEqual(state['status'], 'starting')
            self.assertTrue(state['flightActive'])
        finally:
            release.set()
        self.wait(session, lambda s:s['status'] in ('running', 'planning'))


if __name__ == '__main__':
    unittest.main()

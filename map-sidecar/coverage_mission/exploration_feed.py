"""Measured exploration snapshots for the existing 8770 console.

This adapter never controls an aircraft or turns a predicted cell into evidence.
The saved purple reference, executable path and actual trajectory remain separate.
"""
import copy
import re
import threading
import time
from pathlib import Path

import numpy as np

from .live_feed import LiveReader, atomic


def _points(items):
    result = []
    for item in items or []:
        if isinstance(item, dict):
            item = item.get('pose', item)
            xyz = item.get('position', [item.get('x'), item.get('y'), item.get('z')])
        else:
            xyz = item
        if not isinstance(xyz, (list, tuple)) or len(xyz) < 3:
            raise ValueError('Invalid route or trajectory position')
        value = list(map(float, xyz[:3]))
        if not np.isfinite(value).all():
            raise ValueError('Non-finite route or trajectory position')
        result.append(value)
    return result


class ExplorationPublisher:
    def __init__(self, root, world):
        self.root, self.world = Path(root), world
        self.base = self.root/'coverage_runs'/'cli-live'
        self.reader = LiveReader(self.root)
        self.lock = threading.RLock()
        self.last_write = -float('inf')
        self.warning = ''
        self.run_id = None
        self.identifier = None
        self.folder = None
        self.seen = set()
        self.events = []
        self.history = []
        self.last_stamp = None
        self.last_pose = None
        self.rgb = None

    def _run(self, snapshot):
        run = snapshot.get('runId')
        if not run:
            return False  # A read-only observer never replaces another task feed.
        if not isinstance(run, str) or not re.fullmatch(r'[A-Za-z0-9_-]{1,80}', run):
            raise ValueError('Invalid exploration run ID')
        if self.run_id == run:
            return True
        self.run_id, self.identifier = run, 'exploration-'+run
        self.folder = self.base/self.identifier
        self.seen, self.events, self.history = set(), [], []
        self.last_stamp, self.last_pose = None, None
        self.rgb = None
        self.last_write = -float('inf')
        return True

    def _available(self):
        # A UI publisher is not permission to take over another task's console.
        current = self.reader.state()
        if current and current.get('id') != self.identifier and current.get('workerActive'):
            self.warning = 'Another active task owns the 8770 live feed'
            return False
        return True

    def _evidence(self, snapshot):
        evidence = snapshot.get('evidence') or {}
        grid = evidence.get('grid') or {}
        w = self.world
        if (grid.get('width') != w.w or grid.get('height') != w.h or
                grid.get('resolution') != w.resolution or
                not np.allclose(grid.get('bounds', []), w.bounds, rtol=0, atol=1e-7)):
            raise ValueError('Evidence must match the original native grid')
        n = w.w*w.h
        def ids(name):
            values = evidence.get(name, [])
            if not isinstance(values, list) or any(isinstance(i, bool) or not isinstance(i, int) or i < 0 or i >= n for i in values):
                raise ValueError('Invalid native observation indices: '+name)
            return sorted(set(values))
        seen, blocked = ids('seenCells'), ids('blockedCells')
        visible, unknown, blue = ids('visibleCells'), ids('unknownCells'), ids('blueCells')
        quality_limited = ids('qualityLimitedCells')
        target = w.target.ravel()
        if any(not target[i] for i in seen):
            raise ValueError('Confirmed ground indices must stay in the target denominator')
        if any(not target[i] for i in quality_limited) or set(quality_limited) & (set(blocked) | set(unknown) | set(visible)):
            raise ValueError('Quality-limited evidence must be supported known ground, not unknown or occluded')
        states = evidence.get('states')
        if not isinstance(states, list) or len(states) != n or any(v not in (0, 1, 2, 3, 4, 6) for v in states):
            raise ValueError('Invalid native observation states')
        # Only accepted native seen IDs can paint cumulative green. Route masks
        # and the coarse preview never enter this code path.
        states = list(states)
        confirmed = set(seen)
        for i, code in enumerate(states):
            if code == 2 and i not in confirmed:
                raise ValueError('Green cell lacks measured native evidence')
        for i in seen:
            states[i] = 2
        return evidence, states, seen, visible, blocked, unknown, blue, quality_limited

    def _snapshot(self, snapshot):
        evidence, states, seen, visible, blocked, unknown, blue, quality_limited = self._evidence(snapshot)
        elapsed = max(0., float(snapshot.get('elapsed', 0.)))
        settings = snapshot.get('settings') or {}
        source_metrics = evidence.get('metrics') or snapshot.get('metrics') or {}
        target_area = float(self.world.target.sum()*self.world.resolution**2)
        covered = len(seen)*self.world.resolution**2
        if abs(float(source_metrics.get('coveredArea', covered))-covered) > 1e-5:
            raise ValueError('Ground area and native evidence do not agree')
        if abs(float(source_metrics.get('targetArea', target_area))-target_area) > 1e-5:
            raise ValueError('Ground denominator changed during map synchronization')
        pose = copy.deepcopy(snapshot.get('vehiclePose') or evidence.get('vehiclePose'))
        camera_pose = copy.deepcopy(evidence.get('cameraPose') or snapshot.get('cameraPose') or pose)
        if camera_pose is None:
            raise ValueError('No measured camera pose is available')
        stamp = evidence.get('stamp')
        if stamp is not None and stamp != self.last_stamp:
            fresh_seen = set(seen)
            if not self.seen.issubset(fresh_seen):
                raise ValueError('Cumulative evidence regressed within the same run')
            self.events.append(dict(t=elapsed, pose=camera_pose, new=sorted(fresh_seen-self.seen),
                                    visible=visible, blocked=blocked, unknown=unknown, blue=blue,
                                    qualityLimited=quality_limited,
                                    executedFrames=int((snapshot.get('routeExecution') or {}).get('completedFrames', 0))))
            self.seen, self.last_stamp = fresh_seen, stamp
            self.history.append(dict(t=elapsed, area=covered, coverage=covered/max(1e-9, target_area)))
        trail = []
        for item in snapshot.get('trail', []):
            xyz = _points([item])[0]
            trail.append(xyz+[float(item.get('elapsed', 0.)), float(item.get('yaw', 0.)), float(item.get('pitch', -45.))])
        distance = sum(float(np.linalg.norm(np.subtract(b[:3], a[:3]))) for a, b in zip(trail, trail[1:]))
        plan_container = snapshot.get('plan') or {}
        route = plan_container.get('route', plan_container)
        plan = _points(route.get('points', []))
        execution = copy.deepcopy(snapshot.get('routeExecution') or plan_container.get('routeExecution') or {})
        reference = _points(execution.get('sourcePoints') or route.get('sourcePoints') or route.get('referencePoints') or route.get('points', []))
        execution.update(scene=snapshot.get('scene'), sessionId=snapshot.get('sessionId'),
                         runId=self.run_id, executionMode=snapshot.get('executionMode', settings.get('executionMode', 'dynamic')),
                         phase=snapshot.get('status'), actualOnly=True, controlPage='http://127.0.0.1:8771/',
                         referencePlan=reference, nativeResolution=self.world.resolution)
        phase = snapshot.get('status', 'preflight')
        terminal = phase in ('complete', 'disconnected', 'error') and not snapshot.get('flightActive')
        external_phase = 'finished' if terminal else phase
        status = 'complete' if phase in ('complete', 'disconnected') else 'error' if phase == 'error' else 'paused' if phase == 'paused' else 'running'
        metrics = dict(source_metrics, coveredArea=covered, targetArea=target_area,
                       remainingArea=max(0., target_area-covered), coverage=covered/max(1e-9, target_area),
                       elapsed=elapsed, budget=float(snapshot.get('budget', settings.get('budget', 0.))),
                       pathLength=round(distance, 3), observedFrames=int(source_metrics.get('frames', 0)),
                       unknownArea=max(0., target_area-float(source_metrics.get('knownGroundArea', 0.))),
                       planningMs=float((snapshot.get('planning') or {}).get('wallSeconds', 0.))*1000.,
                       planningTotalSeconds=float((snapshot.get('planning') or {}).get('wallSeconds', 0.)),
                       largestUnseenArea=None, constraintViolations=0, predictionFalsePositiveRate=None)
        data = dict(schema=1, id=self.identifier, status=status,
                    reason=snapshot.get('stopReason') or snapshot.get('reason') or snapshot.get('error'),
                    strategy='saved-route' if execution['executionMode'] == 'saved-route' else 'dynamic',
                    mode='live-control' if snapshot.get('flightActive') else 'live-observe',
                    pose=pose, cameraPose=snapshot.get('cameraPose'), metrics=metrics, states=states,
                    visible=visible, currentOccluded=blocked, trail=trail, plan=plan, referencePlan=reference,
                    qualityLimitedCells=quality_limited,
                    qualityThresholds=copy.deepcopy(evidence.get('qualityThresholds')),
                    qualityMeaning=evidence.get('qualityMeaning'),
                    candidates=[], decisions=[], history=copy.deepcopy(self.history),
                    config=dict(budget=metrics['budget'], max_altitude=float(settings.get('maxAltitude', 60.)),
                                speed=float(settings.get('speed', 2.)), clearance=float(settings.get('clearance', 3.))),
                    external=True, externalPhase=external_phase, updatedAt=time.time(),
                    predictionExecution=execution, landing=snapshot.get('landing'),
                    algorithms=dict(observed='AirSim DepthPlanar native ground evidence',
                                    planning='Pinned saved purple route' if execution['executionMode'] == 'saved-route' else 'Live coverage planner'))
        if snapshot.get('error'):
            data['executionError'] = snapshot['error']
        return data

    def publish(self, snapshot, rgb=None, force=False):
        with self.lock:
            if not self._run(snapshot) or not self._available():
                return False
            if not force and time.monotonic()-self.last_write < 1.:
                return False
            data = self._snapshot(snapshot)
            self.folder.mkdir(parents=True, exist_ok=True)
            if not (self.folder/'world.json').exists():
                world = self.world.public()
                world['name'] = str(snapshot.get('scene', self.world.name))+' · 紫色预测航线执行'
                atomic(self.folder/'world.json', world)
            atomic(self.folder/'state.json', data)
            if rgb and snapshot.get('status') not in ('landing', 'landing_failed', 'complete', 'disconnected'):
                self.rgb = rgb
            if self.rgb:
                atomic(self.folder/'camera.png', self.rgb, True)
            if data['externalPhase'] == 'finished':
                full = dict(data, world=self.world.public(), events=copy.deepcopy(self.events),
                            notes=['Ground coverage comes only from native measured depth evidence; source route masks never paint green.',
                                   'Purple is the saved reference; orange is executable routing; blue is the actual trajectory.'])
                atomic(self.folder/'replay.json', full)
            # Recheck before publishing the shared pointer: a separate task may
            # have begun while this (potentially large) snapshot was serialized.
            if not self._available():
                return False
            atomic(self.base/'latest.json', dict(id=self.identifier, phase=data['externalPhase'], updatedAt=data['updatedAt']))
            self.last_write, self.warning = time.monotonic(), ''
            return True

    def finish(self, snapshot, rgb=None):
        return self.publish(snapshot, rgb, force=True)

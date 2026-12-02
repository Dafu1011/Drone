"""Pin a displayed route, preserve observation order, and validate its execution.

Only takeoff-point connectors and explicitly reported obstacle detours are added.
No coverage reward, candidate selection or visit-order optimization runs here.
"""
import copy
import hashlib
import json
import math
import time

import numpy as np

from .m1.camera_fov import Pose
from .planner import Config, Planner


class SavedRouteBuilder:
    def __init__(self, preview, layer=0):
        self.preview = copy.deepcopy(preview)
        self.layer_index = int(layer)
        self.layer = self.preview['layers'][self.layer_index]
        self.source = copy.deepcopy(self.layer['route'])
        self.source_hash = hashlib.sha256(json.dumps(self.source, sort_keys=True,
            separators=(',', ':'), allow_nan=False).encode()).hexdigest()

    @property
    def source_identity(self):
        return dict(sourceId=self.preview.get('id'), sourceLayer=self.layer_index, sourceHash=self.source_hash)

    def __call__(self, *, world, current, camera, seen, budget_remaining, home,
                 navigation=None, options=None):
        options = dict(options or {})
        speed = float(options.get('speed', 2.))
        clearance = float(options.get('clearance', 3.))
        if not np.isfinite(speed) or not 1. <= speed <= 3.:
            raise ValueError('Saved-route execution speed must be 1..3 m/s')
        source_frames = self.source.get('frames', [])
        if len(source_frames) < 2:
            raise ValueError('The selected purple route is empty')
        poses = [Pose(**{k: float(f['pose'][k]) for k in ('x', 'y', 'z', 'yaw', 'pitch')}) for f in source_frames]
        z = float(self.layer['z'])
        if not all(np.isfinite([p.x, p.y, p.z, p.yaw, p.pitch]).all() and abs(p.z-z) < .01 for p in poses):
            raise ValueError('Saved route must contain finite poses at the selected fixed height')
        if abs(current.z-z) > .5 or abs(home.z-z) > .5:
            raise ValueError('Actual takeoff height does not match the selected purple route')
        # Planner.path normally considers higher cruise levels. Pin its ceiling
        # here so an obstacle repair cannot silently alter the selected layer.
        cfg = Config(budget=1800., speed=speed, clearance=clearance,
                     min_altitude=max(5., clearance+.5), max_altitude=z+.5)
        planner = Planner(world, camera, cfg, home)
        planner.navigation = navigation or world
        safe = lambda a, b: planner.safe_segment(a, b, 1.)

        def path(a, b):
            result = planner.path(a, b, deadline=time.perf_counter()+5.)
            if not result or any(abs(p[2]-z) > .5 for p in result):
                raise ValueError('No safe fixed-height connector for the selected purple route')
            if any(not safe(a, b) for a, b in zip(result, result[1:])):
                raise ValueError('Saved-route connector failed native navigation validation')
            return result

        events = [dict(pose=current.public(), kind='start', sourceFrame=None, segmentRole='join')]
        repairs = []
        def append_connector(points, yaw, pitch, role):
            for point in points[1:]:
                if np.linalg.norm(np.subtract(point, [events[-1]['pose'][k] for k in ('x','y','z')])) < .01:
                    continue
                events.append(dict(pose=Pose(*point, yaw, pitch).public(), kind='transit',
                                   sourceFrame=None, segmentRole=role))

        join = path(current.position, poses[0].position)
        append_connector(join, poses[0].yaw, poses[0].pitch, 'join')
        previous = poses[0]
        skipped = []
        for index, (frame, pose) in enumerate(zip(source_frames, poses)):
            if not safe(pose.position, pose.position):
                if frame['kind'] != 'transit' or not options.get('allowSafetyDetours', True):
                    raise ValueError('Purple route observation/turn point %d violates execution clearance' % index)
                skipped.append(index)
                continue
            if skipped or not safe(previous.position, pose.position):
                if not options.get('allowSafetyDetours', True):
                    raise ValueError('Purple route segment before frame %d violates execution clearance' % index)
                detour = path(previous.position, pose.position)
                repairs.append(dict(beforeSourceFrame=index, skippedTransitFrames=list(skipped),
                                    points=detour, reason='execution-obstacle-clearance'))
                append_connector(detour, pose.yaw, pose.pitch, 'safety-detour')
                skipped = []
            events.append(dict(pose=pose.public(), kind='source-end' if frame['kind']=='complete' else frame['kind'],
                               sourceFrame=index, segmentRole='source'))
            previous = pose
        if skipped:
            raise ValueError('Saved route ends at an unsafe point')
        back = path(previous.position, home.position)
        append_connector(back, home.yaw, home.pitch, 'home')
        events.append(dict(pose=home.public(), kind='complete', sourceFrame=None, segmentRole='home'))

        elapsed = distance = 0.
        old = current
        for event in events:
            pose = Pose(**event['pose'])
            step = float(np.linalg.norm(pose.position-old.position))
            turn = abs((pose.yaw-old.yaw+180)%360-180)/60.+abs(pose.pitch-old.pitch)/60.
            elapsed += step/speed+turn+(1. if event['kind']=='observe' else 0.)
            distance += step
            event.update(time=elapsed, point=dict(event['pose'], time=elapsed))
            old = pose
        # Wall-clock execution also captures images, checks clearance and settles
        # each bounded segment. Reserve this overhead rather than reusing the
        # static 5 m/s preview's duration as a flight promise.
        required = int(math.ceil(2.*elapsed+2.*len(events)+30.))
        source_points = [dict(f['pose']) for f in source_frames]
        executable_points = [dict(e['pose'], time=e['time']) for e in events]
        execution = dict(**self.source_identity, height=float(self.layer['height']),
                         sourcePointCount=len(source_frames), sourceObservationCount=sum(f['kind']=='observe' for f in source_frames),
                         sourcePoints=source_points, estimatedDuration=round(elapsed, 3),
                         requiredBudget=required, sourceDuration=float(self.source['duration']),
                         sourceSpeed=float(self.preview.get('options', {}).get('speed', 5.)),
                         actualSpeed=speed, originalOrderPreserved=True,
                         observationOrderPreserved=True, safetyDetours=repairs,
                         joinPoints=join, homePoints=back, actualDistance=distance,
                         predictionFov=float(self.preview.get('options', {}).get('hfov', 120.)),
                         actualFov=math.degrees(2.*math.atan(camera.width/(2.*camera.K[0,0]))),
                         budgetMeaning='conservative wall-clock allowance including capture/settling/return',
                         status='validated', completedFrames=0, totalFrames=len(events))
        return dict(route=dict(points=executable_points, frames=events, duration=elapsed, distance=distance,
                               returnIncluded=True, predictionOnly=False, visibleCells=[],
                               method='saved purple route in original observation order',
                               status='validated', actualObservedArea=0.),
                    routeExecution=execution, planning=dict(savedRoute=True, returnReserve=30.))

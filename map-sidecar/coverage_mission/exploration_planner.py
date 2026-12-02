"""Live route adapter: measured camera, native evidence and safe return reserve.

Pure geometry only; this module never controls AirSim or records observations.
"""
import hashlib
import math
import time

import numpy as np

from .m1.camera_fov import Pose
from .planner import Config, Planner
from .prediction import (_cells, _stride, _Visibility, _Navigation, _safe_mask,
                         _candidate_view, _route, _empty_route, _gap_proposals)


class LiveRouteBuilder:
    def __init__(self, preview=None):
        self.preview = preview or {}
        self.cache = None
        self.revision = 0
        self.flight_z = None

    @staticmethod
    def _signature(world, navigation, camera, z, clearance, spacing, cell_size):
        digest = hashlib.sha256()
        for value in (world.surface, world.ground, world.known, world.target, navigation.surface, camera.K):
            digest.update(np.ascontiguousarray(value).tobytes())
        digest.update(repr((world.bounds, world.resolution, z, clearance, spacing, cell_size,
                            camera.width, camera.height, camera.max_range)).encode())
        return digest.hexdigest()

    def __call__(self, *, world, current, camera, seen, budget_remaining, home, navigation=None, options=None):
        started = time.monotonic()
        options = dict(options or {})
        navigation = navigation or world
        if not np.isfinite(budget_remaining):
            raise ValueError('Budget must be finite')
        if budget_remaining <= 0:
            return dict(route=_empty_route(0., 'time_budget'))
        seen = np.asarray(seen, bool).ravel()
        if seen.size != world.target.size:
            raise ValueError('Live evidence must use native ground grid IDs')
        speed = float(options.get('speed', 2.))
        if not .2 <= speed <= 3.:
            raise ValueError('Live planner speed must match the controller limit of 3 m/s')
        if 'targetAltitude' in options:
            self.flight_z = float(options['targetAltitude'])
        elif self.flight_z is None:
            self.flight_z = float(current.z)
        z = self.flight_z
        clearance = float(options.get('clearance', 3.))
        # Match execution's extra lateral tracking clearance conservatively.
        safe_clearance = clearance + 1.
        spacing = max(20., float(self.preview.get('options', {}).get('spacing', 24.)))
        cell_size = max(3., float(self.preview.get('effectiveCellSize', 3.)))
        datum = float(np.median(world.ground[np.isfinite(world.ground)]))
        cfg = Config(budget=max(10., min(3600., float(budget_remaining))), speed=speed,
                     clearance=clearance, min_altitude=3.,
                     max_altitude=float(options.get('maxAltitude', 60.)), reserve=20.)
        # Config requires min_altitude strictly above clearance.
        cfg.min_altitude = max(5., clearance+.5)
        returning = Planner(world, camera, cfg, home)
        returning.navigation = navigation
        back = returning.path(current.position, home.position, deadline=time.perf_counter()+2.)
        if not back:
            raise RuntimeError('No verified return corridor from actual position')
        return_distance = sum(float(np.linalg.norm(np.subtract(b, a))) for a, b in zip(back, back[1:]))
        reserve = max(20., float(options.get('returnReserve', 20.))) + 2.*return_distance/speed
        remaining = float(budget_remaining)-reserve
        if remaining < 5.:
            return dict(route=_empty_route(max(0., remaining), 'budget_reserved_for_return'),
                        planning=dict(returnReserve=reserve, seconds=time.monotonic()-started))
        key = self._signature(world, navigation, camera, z, safe_clearance, spacing, cell_size)
        rebuilt = self.cache is None or self.cache['key'] != key
        if rebuilt:
            stride = _stride(world, cell_size, 2500)
            cells = _cells(world, stride)
            settings = dict(hfov=90., maxRange=float(camera.max_range))
            visibility = _Visibility(world, cells, datum, settings)
            visibility.camera = camera
            safe = _safe_mask(navigation, z, safe_clearance)
            nav = _Navigation(navigation, safe)
            nodes, positions, effective_spacing = nav.candidates([current.x, current.y], spacing)
            if not positions:
                raise RuntimeError('Actual position has no safe connector to the live planning graph')
            # Bound setup time; distributed lattice remains, then add gap candidates.
            if len(positions) > 48:
                keep = np.unique(np.r_[0, np.linspace(1, len(positions)-1, 47).astype(int)])
                positions = [positions[i] for i in keep]
                nodes = [nodes[i] for i in keep]
            candidates, masks = [], []
            opportunity = np.zeros(len(cells), int)
            area = np.array([c['area'] for c in cells])
            for position in positions:
                candidate, view_masks, union, _ = _candidate_view(visibility, position, z, len(candidates))
                candidates.append(candidate); masks.append(view_masks); opportunity += union
            for node in _gap_proposals(nav, positions, visibility, opportunity, area, effective_spacing)[:4]:
                position = nav.xy[node].tolist()
                candidate, view_masks, union, _ = _candidate_view(visibility, position, z, len(candidates))
                candidates.append(candidate); masks.append(view_masks); opportunity += union
            groups = np.full(world.target.size, -1, np.int32)
            native_ids = np.arange(world.target.size).reshape(world.h, world.w)
            ground_known = world.known & np.isfinite(world.ground) & np.isfinite(world.surface)
            for i, cell in enumerate(cells):
                x0, y0, x1, y1 = cell['bounds']
                a, b = np.rint((np.array([x0, y0])-world.bounds[:2])/world.resolution).astype(int)
                A, B = np.rint((np.array([x1, y1])-world.bounds[:2])/world.resolution).astype(int)
                native = native_ids[b:B,a:A]
                member = world.target[b:B,a:A] & (ground_known[b:B,a:A] == cell['known'])
                groups[native[member]] = i
            self.cache = dict(key=key, cells=cells, visibility=visibility, safe=safe, nav=nav,
                              candidates=candidates, masks=masks, groups=groups,
                              effectiveCellSize=stride*world.resolution)
        cache = self.cache
        visibility, nav = cache['visibility'], cache['nav']
        # A completed native pixel reduces only its own area, never an entire
        # aggregate block. This is the sole observation-dependent planning input.
        valid = cache['groups'] >= 0
        area = np.bincount(cache['groups'][valid],
                          weights=(~seen[valid])*world.resolution**2,
                          minlength=len(cache['cells']))
        if area.sum() <= 0:
            return dict(route=_empty_route(remaining, 'candidate_ground_observed'))
        current_candidate, current_masks, _, _ = _candidate_view(visibility, [current.x, current.y], z, 0)
        candidates, masks, nodes, positions = [current_candidate], [current_masks], [], [[current.x, current.y]]
        anchor = nav.anchor(positions[0])
        if anchor is None:
            raise RuntimeError('Actual position lost the navigation connector')
        nodes.append(anchor)
        for candidate, view_masks in zip(cache['candidates'], cache['masks']):
            position = [candidate['x'], candidate['y']]
            if np.linalg.norm(np.subtract(position, positions[0])) < 1.:
                continue
            node = nav.anchor(position)
            if node is None:
                continue
            candidates.append(dict(candidate, id=len(candidates)))
            masks.append(view_masks); nodes.append(node); positions.append(position)
        nav.prepare(nodes, positions)
        settings = dict(speed=speed, budget=remaining, yaw=float(current.yaw), pitch=float(current.pitch))
        route = _route(nav, candidates, masks, visibility, area, settings, z, refinement_seconds=6.)
        route['remainingGroundArea'] = float(area.sum())
        route['coverageMeaning'] = 'predicted newly observable area within remaining native ground evidence'
        route['actualObservedArea'] = float(np.count_nonzero(seen & world.target.ravel())*world.resolution**2)
        self.revision += 1
        # Retain cached candidate ray results, discard transient trajectory points.
        keep_positions = {(c['x'], c['y'], c['z']) for c in cache['candidates']}
        visibility.cache = {k: v for k, v in visibility.cache.items() if k in keep_positions}
        return dict(route=route, planning=dict(revision=self.revision, rebuiltGeometry=rebuilt,
                    seconds=time.monotonic()-started, returnReserve=reserve,
                    cameraWidth=camera.width, cameraHeight=camera.height,
                    hfov=math.degrees(2*math.atan(camera.width/(2*camera.K[0, 0]))),
                    maxRange=camera.max_range, speed=speed,
                    effectiveCellSize=cache['effectiveCellSize'], candidateCount=len(candidates)))

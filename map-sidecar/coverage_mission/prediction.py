"""Read-only, fixed-height coverage preassessment over a conservative height field.

Nothing in this module reads target annotations, controls a vehicle, or records an
observation. Coverage is an area-weighted prediction at sampled ground points.
Raster rows increase northwards; yaw zero is north and positive yaw turns east.
"""
import math
import time
from types import SimpleNamespace

import numpy as np
from scipy.ndimage import maximum_filter
from scipy.sparse import coo_matrix
from scipy.sparse.csgraph import dijkstra
from scipy.spatial import cKDTree

from .m1.camera_fov import Camera, Pose
from .m1.visibility_engine import line_of_sight as optical_ground_los
from .planner import Config
from .world import navigation_surface


MAX_CANDIDATES = 120
MAX_TARGET_SAMPLES = 3500
MAX_DISPLAY_CELLS = 16000
MAX_NAV_CELLS = 24000
HEADINGS = tuple((yaw, pitch) for yaw in range(0, 360, 60) for pitch in (-30, -60, -90))


def _number(value, name, low, high):
    if isinstance(value, (bool, str)) or not isinstance(value, (int, float, np.number)):
        raise ValueError(name + ' must be a finite number')
    value = float(value)
    if not np.isfinite(value) or not low <= value <= high:
        raise ValueError('%s must be between %s and %s' % (name, low, high))
    return value


def _options(options):
    if options is not None and not isinstance(options, dict):
        raise ValueError('options must be an object')
    source = options or {}
    heights = source.get('heights', [20, 30, 50])
    if not isinstance(heights, (list, tuple)) or not 1 <= len(heights) <= 5:
        raise ValueError('heights must contain 1 to 5 heights above the common ground datum')
    values = dict(heights=list(dict.fromkeys(_number(v, 'height', 5, 150) for v in heights)))
    budget = source.get('budget', 300)
    values['budget'] = None if budget is None else _number(budget, 'budget', 5, 7200)
    values['cameraOcclusion'] = source.get('cameraOcclusion', True)
    if not isinstance(values['cameraOcclusion'], bool):
        raise ValueError('cameraOcclusion must be a boolean')
    for name, default, low, high in [('spacing', 20, 5, 100),
                                    ('cellSize', 2, .5, 20), ('hfov', 120, 20, 160),
                                    ('maxRange', 200, 5, 350), ('speed', 5, .2, 15),
                                    ('clearance', 3, .5, 15), ('yaw', 0, -360, 360),
                                    ('pitch', -45, -90, 0)]:
        values[name] = _number(source.get(name, default), name, low, high)
    values['yaw'] %= 360
    if source.get('start') is not None:
        start = source['start']
        if not isinstance(start, (list, tuple)) or len(start) != 2:
            raise ValueError('start must be [east, north] in map metres')
        values['start'] = [_number(v, 'start', -1e8, 1e8) for v in start]
    return values


def _validate_world(world):
    shape = np.shape(world.surface)
    if len(shape) != 2 or min(shape) < 1 or np.prod(shape) > 600000:
        raise ValueError('Use a nonempty Scene grid with at most 600000 native cells')
    if np.shape(world.ground) != shape or np.shape(world.target) != shape:
        raise ValueError('Ground, obstacle and target grids must share a shape')
    if not np.isfinite(world.resolution) or not .1 <= world.resolution <= 20:
        raise ValueError('Invalid native map resolution')
    if len(world.bounds) != 4 or not np.isfinite(world.bounds).all():
        raise ValueError('Invalid map bounds')
    if not np.allclose(np.asarray(world.bounds[:2]) + np.array(shape[::-1]) * world.resolution,
                       world.bounds[2:]):
        raise ValueError('Map bounds do not match native grid dimensions')
    if not np.isfinite(world.ground).any():
        raise ValueError('Scene has no finite ground datum')
    if not np.asarray(world.target, bool).any():
        raise ValueError('Scene has no target ground area')


def _known(world):
    mask = np.isfinite(world.surface) & np.isfinite(world.ground)
    if hasattr(world, 'known'):
        mask &= np.asarray(world.known, bool)
    return mask


def _ray_world(world, *, reviewed_ground=False):
    # G evidence and H occupancy are separate. An uncertain ground classification
    # does not erase a measured obstacle height or make its entire air column solid.
    surface = np.where(np.isfinite(world.surface), world.surface, np.nan)
    upper = getattr(world, 'reviewed_optical_upper', None) if reviewed_ground else None
    support = None
    if upper is not None:
        support = np.isfinite(upper) & world.target & _known(world)
        # The upper bound establishes which contradictory raw H returns were
        # disproved. It is not the optical surface. Using that clearance
        # envelope as the floor blocks shallow rays before they reach it.
        surface[support] = world.ground[support]
    return SimpleNamespace(surface=surface, ground=world.ground, ground_support=support,
                           resolution=world.resolution, bounds=world.bounds,
                           w=world.w, h=world.h, index=world.index)


def _stride(world, desired, maximum):
    stride = max(1, int(math.ceil(desired / world.resolution)))
    while math.ceil(world.w / stride) * math.ceil(world.h / stride) > maximum:
        stride += 1
    return stride


def _blocks(world, stride):
    for y in range(0, world.h, stride):
        for x in range(0, world.w, stride):
            yield x, y, min(x + stride, world.w), min(y + stride, world.h)


def _cells(world, stride):
    cells = []
    known = _known(world)
    r = world.resolution
    for x, y, X, Y in _blocks(world, stride):
        target = world.target[y:Y, x:X]
        for verified in (True, False):
            member = target & (known[y:Y,x:X] == verified)
            yy, xx = np.nonzero(member)
            if not len(xx):
                continue
            centre = np.argmin((xx+.5-(X-x)/2)**2 + (yy+.5-(Y-y)/2)**2)
            ix, iy = x+int(xx[centre]), y+int(yy[centre])
            z = world.ground[iy,ix]
            area = float(len(xx)*r*r)
            cell = dict(id=len(cells), x=float(world.bounds[0]+(ix+.5)*r),
                        y=float(world.bounds[1]+(iy+.5)*r), z=float(z) if np.isfinite(z) else None,
                        area=area, known=verified, knownArea=area if verified else 0.,
                        bounds=[float(world.bounds[0]+x*r), float(world.bounds[1]+y*r),
                                float(world.bounds[0]+X*r), float(world.bounds[1]+Y*r)])
            if not member.all():
                edges = np.diff(np.pad(member.astype(np.int8),((0,0),(1,1))), axis=1)
                rows, starts = np.where(edges==1)
                ends = np.where(edges==-1)[1]
                cell['runs'] = np.column_stack((rows,starts,ends)).ravel().tolist()
            cells.append(cell)
    return cells


def _display(world, stride):
    known = _known(world)
    ground, surface, valid, obstacle_known, target = [], [], [], [], []
    for x, y, X, Y in _blocks(world, stride):
        g, h = world.ground[y:Y, x:X], world.surface[y:Y, x:X]
        ground.append(float(np.median(g[np.isfinite(g)])) if np.isfinite(g).any() else None)
        surface.append(float(np.max(h[np.isfinite(h)])) if np.isfinite(h).any() else None)
        valid.append(int(np.all(known[y:Y, x:X])))
        obstacle_known.append(int(np.isfinite(h).all()))
        target.append(float(np.count_nonzero(world.target[y:Y, x:X])*world.resolution**2))
    return dict(bounds=list(map(float, world.bounds)), resolution=stride*world.resolution,
                width=math.ceil(world.w/stride), height=math.ceil(world.h/stride),
                nativeStride=stride, rowOrder='south-to-north', ground=ground, surface=surface,
                known=valid, groundKnown=valid, obstacleKnown=obstacle_known, targetArea=target)


def _sample_arrays(cells, datum):
    points = np.array([[v['x'], v['y'], datum if v['z'] is None else v['z']] for v in cells], float)
    return points, np.array([v['known'] for v in cells], bool)


def _geometry(camera, pose, points):
    relative = points - pose.position
    rotation = camera.rotation(pose)
    local = [sum(relative[:, j] * row[j] for j in range(3)) for row in rotation]
    depth = local[2]
    # Same rectilinear image bounds as Camera.project, without its unused OpenCV work.
    u = camera.K[0, 0]*local[0] / np.maximum(depth, 1e-12) + camera.K[0, 2]
    v = camera.K[1, 1]*local[1] / np.maximum(depth, 1e-12) + camera.K[1, 2]
    fov = (depth > .1) & (u >= 0) & (u < camera.width-1) & (v >= 0) & (v < camera.height-1)
    in_range = np.einsum('ij,ij->i', relative, relative) <= camera.max_range**2
    return fov, in_range


class _Visibility:
    def __init__(self, world, cells, datum, options, *, reviewed_ground=False):
        self.world = _ray_world(world, reviewed_ground=reviewed_ground) if options.get('cameraOcclusion', True) else None
        self.points, self.known = _sample_arrays(cells, datum)
        self.camera = Camera(hfov=options['hfov'], max_range=options['maxRange'])
        self.cache = {}

    def rays(self, position):
        if self.world is None:
            return self.known, ~self.known
        key = tuple(map(float, position))
        if key not in self.cache:
            distance = np.linalg.norm(self.points - np.asarray(position), axis=1)
            ids = np.flatnonzero(self.known & (distance <= self.camera.max_range))
            visible, unknown = np.zeros(len(self.points), bool), ~self.known.copy()
            los, uncertain = optical_ground_los(self.world, position, self.points[ids])
            visible[ids] = los
            unknown[ids] |= uncertain
            self.cache[key] = visible, unknown
        return self.cache[key]

    def mask(self, pose):
        fov, in_range = _geometry(self.camera, pose, self.points)
        los, unknown = self.rays(pose.position)
        return fov & in_range & los, fov & in_range, unknown

    def public(self, pose):
        visible, eligible, unknown = self.mask(pose)
        fov, in_range = _geometry(self.camera, pose, self.points)
        return dict(pose=pose.public(), visibleCells=np.flatnonzero(visible).tolist(),
                    blockedCells=np.flatnonzero(eligible & ~visible & ~unknown).tolist(),
                    unknownCells=np.flatnonzero(eligible & unknown).tolist(),
                    outOfViewCells=np.flatnonzero(~eligible).tolist(),
                    outsideRangeCells=np.flatnonzero(~in_range).tolist(),
                    outsideFovCells=np.flatnonzero(in_range & ~fov).tolist(),
                    rangeCells=np.flatnonzero(in_range).tolist())


def _safe_mask(world, z, clearance, *, surface=None, tracking_margin=0.):
    radius = int(math.ceil((clearance+tracking_margin)/world.resolution))
    surface = world.surface if surface is None else surface
    obstacle = np.where(np.isfinite(surface), surface, np.inf)
    inflated = maximum_filter(obstacle, size=2*radius+1, mode='constant', cval=np.inf)
    return np.isfinite(inflated) & (z > inflated+clearance)


def _preview_route_mask(world, z, clearance):
    if world.metadata.get('source') != 'atlas':
        return _safe_mask(world, z, clearance)
    surface = navigation_surface(world, Config.obstacle_height_margin)
    return _safe_mask(world, z, clearance, surface=surface, tracking_margin=1.)


def _segment_safe(world, safe, a, b):
    """Exact supercover traversal, including both side cells at grid corner ties."""
    a, b = np.asarray(a)[:2], np.asarray(b)[:2]
    cell, end = world.index(a), world.index(b)
    delta = b-a
    step = np.sign(delta).astype(int)
    tmax, inc = np.full(2, np.inf), np.full(2, np.inf)
    for axis in range(2):
        if abs(delta[axis]) > 1e-12:
            inc[axis] = world.resolution/abs(delta[axis])
            boundary = world.bounds[axis]+(cell[axis]+(step[axis] > 0))*world.resolution
            tmax[axis] = (boundary-a[axis])/delta[axis]
    def valid(c):
        return 0 <= c[0] < world.w and 0 <= c[1] < world.h and safe[c[1], c[0]]
    # A point on a grid face or corner touches both incident columns on
    # that axis. Check the actual endpoints explicitly, in either direction.
    for point in (a, b):
        grid = (point - world.bounds[:2]) / world.resolution
        incident = []
        for value in grid:
            face = round(value)
            incident.append((face-1, face) if abs(value-face) <= 1e-10 else (math.floor(value),))
        if any(not valid((x, y)) for x in incident[0] for y in incident[1]):
            return False
    for _ in range(world.w+world.h+4):
        if not valid(cell):
            return False
        if np.array_equal(cell, end):
            return True
        next_t = np.min(tmax)
        # At a terminal corner with mixed axis signs the next diagonal voxel
        # can differ from floor(b). Extending the DDA until it happens to
        # find that voxel would check unrelated obstacles beyond the segment.
        if next_t >= 1.:
            return True
        axes = tmax <= next_t+1e-12
        if axes.all():
            for axis in range(2):
                side = cell.copy()
                side[axis] += step[axis]
                if not valid(side):
                    return False
        cell += axes*step
        tmax = np.where(axes, tmax+inc, tmax)
    return False


class _Navigation:
    def __init__(self, world, safe):
        self.world, self.safe = world, safe
        self.stride = _stride(world, max(2., world.resolution), MAX_NAV_CELLS)
        self.step = self.stride*world.resolution
        self.width, self.height = math.ceil(world.w/self.stride), math.ceil(world.h/self.stride)
        self.free = np.array([np.all(safe[y:Y, x:X]) for x, y, X, Y in _blocks(world, self.stride)]).reshape(self.height, self.width)
        yy, xx = np.indices(self.free.shape)
        self.xy = np.column_stack((world.bounds[0]+(xx.ravel()+.5)*self.step,
                                   world.bounds[1]+(yy.ravel()+.5)*self.step))
        self.free &= (self.xy[:, 0] < world.bounds[2]).reshape(self.free.shape)
        self.free &= (self.xy[:, 1] < world.bounds[3]).reshape(self.free.shape)
        ids = np.arange(self.width*self.height).reshape(self.free.shape)
        left = ids[:, :-1][self.free[:, :-1] & self.free[:, 1:]]
        right = ids[:, 1:][self.free[:, :-1] & self.free[:, 1:]]
        bottom = ids[:-1, :][self.free[:-1, :] & self.free[1:, :]]
        top = ids[1:, :][self.free[:-1, :] & self.free[1:, :]]
        u, v = np.r_[left, bottom], np.r_[right, top]
        self.graph = coo_matrix((np.full(len(u)*2, self.step), (np.r_[u, v], np.r_[v, u])),
                               shape=(len(self.xy), len(self.xy))).tocsr()

    def anchor(self, xy):
        ids = np.flatnonzero(self.free)
        if not len(ids):
            return None
        distances = np.linalg.norm(self.xy[ids]-xy, axis=1)
        for i in np.argsort(distances)[:32]:
            if _segment_safe(self.world, self.safe, xy, self.xy[ids[i]]):
                return int(ids[i])
        return None

    def candidates(self, start, spacing):
        stride = max(1, int(math.ceil(spacing/self.step)))
        while True:
            lattice = np.zeros_like(self.free)
            lattice[stride//2::stride, stride//2::stride] = True
            nodes = np.flatnonzero(self.free & lattice)
            if len(nodes) < MAX_CANDIDATES:
                break
            stride += 1
        home_node = self.anchor(start)
        if home_node is None:
            return [], [], stride*self.step
        nodes = [home_node]+[int(v) for v in nodes if int(v) != home_node]
        positions = [list(map(float, start))]+[self.xy[n].tolist() for n in nodes[1:]]
        return nodes, positions, stride*self.step

    def prepare(self, nodes, positions):
        self.nodes, self.positions = nodes, positions
        self.path_cache = {}
        distances, self.predecessors = dijkstra(self.graph, directed=False, indices=nodes, return_predecessors=True)
        self.distances = distances[:, nodes]
        connector = float(np.linalg.norm(np.asarray(positions[0])-self.xy[nodes[0]]))
        self.distances[0, :] += connector
        self.distances[:, 0] += connector
        np.fill_diagonal(self.distances, 0.)

    def path(self, a, b):
        if (a, b) in self.path_cache:
            return self.path_cache[a, b]
        if a == b:
            return [self.positions[a]]
        if not np.isfinite(self.distances[a, b]):
            return None
        if _segment_safe(self.world, self.safe, self.positions[a], self.positions[b]):
            path = [self.positions[a], self.positions[b]]
            self.path_cache[a, b] = path
            return path
        node, source = self.nodes[b], self.nodes[a]
        path = [node]
        while node != source:
            node = int(self.predecessors[a, node])
            if node < 0:
                return None
            path.append(node)
        points = [self.positions[a]]+[self.xy[n].tolist() for n in reversed(path)]+[self.positions[b]]
        # Refine the grid route through native-mask checked straight shortcuts.
        refined, i = [points[0]], 0
        while i < len(points)-1:
            j = len(points)-1
            while j > i+1 and not _segment_safe(self.world, self.safe, points[i], points[j]):
                j -= 1
            if np.linalg.norm(np.asarray(points[j])-refined[-1]) > 1e-8:
                refined.append(points[j])
            i = j
        self.path_cache[a, b] = refined
        return refined


def _turn(a, b):
    return (abs((a[0]-b[0]+180) % 360-180)+abs(a[1]-b[1]))/60.


def _opportunity_bins(opportunity, known, area):
    """Count unique positions, keeping unknown geometry out of the zero bin."""
    bins = []
    for key in ('0', '1', '2', '3', '4+', 'unknown'):
        selected = (~known if key == 'unknown' else
                    known & (opportunity >= 4 if key == '4+' else opportunity == int(key)))
        bins.append(dict(key=key, count=int(selected.sum()), area=float(area[selected].sum())))
    return bins


def _complementary_candidates(candidates, masks, area, nav, options):
    """Explain a cost-aware set-cover ordering without deleting cheap substitutes.

    This ranking unions each P's sampled camera headings. The route must still
    choose individual headings and recompute its marginal gain/insertion cost.
    A redundant union is not a valid reason to delete a nearer flight position.
    """
    unions = [np.logical_or.reduce(views) for views in masks]
    covered = np.zeros(len(area), bool)
    remaining, ranked, selected = set(range(len(candidates))), [], []
    while remaining:
        choices = []
        for i in remaining:
            distance = float(nav.distances[0, i])
            if not np.isfinite(distance):
                continue
            gain = float(area[unions[i] & ~covered].sum())
            seconds = 1.+2.*distance/options['speed']
            if gain > 0:
                choices.append((gain/seconds, gain, -i, i, seconds))
        if not choices:
            break
        score, gain, _, i, seconds = max(choices)
        total = float(area[unions[i]].sum())
        selected.append(candidates[i]['id'])
        ranked.append(dict(candidateId=candidates[i]['id'], rank=len(selected),
            marginalArea=gain, overlapArea=max(0., total-gain), totalArea=total,
            estimatedSeconds=seconds, score=score, reason='new-complementary-area'))
        covered |= unions[i]
        remaining.remove(i)
    for i in sorted(remaining):
        distance = float(nav.distances[0, i])
        total = float(area[unions[i]].sum())
        reason = ('unreachable-from-start' if not np.isfinite(distance) else
                  'no-visible-ground' if total <= 0 else 'redundant-after-selected-union')
        ranked.append(dict(candidateId=candidates[i]['id'], rank=None,
            marginalArea=float(area[unions[i] & ~covered].sum()),
            overlapArea=float(area[unions[i] & covered].sum()), totalArea=total,
            estimatedSeconds=1.+2.*distance/options['speed'] if np.isfinite(distance) else None,
            score=0., reason=reason))
    by_id = {row['candidateId']:row for row in ranked}
    for candidate in candidates:
        row = by_id[candidate['id']]
        candidate.update(keySelected=row['rank'] is not None, keyRank=row['rank'])
    return dict(selectedIds=selected, ranked=ranked, coveredArea=float(area[covered].sum()),
        method='greedy complementary position union / conservative home round-trip seconds',
        routeUse='Tie priority only: all reachable substitutes remain eligible; insertion rechecks single-heading marginal area and actual added time.',
        unionMeaning='Union over sampled camera headings at P, not one instantaneous camera view',
        hardDeletion=False)


def _route(nav, candidates, masks, visibility, area, options, z, *, refinement_seconds=None):
    home_view = (options['yaw'], options['pitch'])
    budget = options['budget']
    time_limit = math.inf if budget is None else budget
    home = Pose(*nav.positions[0], z, *home_view)
    initial = visibility.mask(home)[0]
    covered, visits, decision_trace, segment_evaluations = initial.copy(), [], [], {}
    # Multi-stop budgeted insertion: consider every insertion slot, then refine paths.
    def cost(route):
        sequence = [(0, home_view)]+route+[(0, home_view)]
        return 1.+len(route)+sum(nav.distances[a[0], b[0]]/options['speed']+_turn(a[1], b[1])
                               for a, b in zip(sequence, sequence[1:]))
    seed_stop = 'bounded-stop-count-reached'
    budget_rejected_insertions = 0
    for _ in range(16):
        proposals = []
        for i, view_masks in enumerate(masks):
            if any(v[0] == i for v in visits) or not np.isfinite(nav.distances[0, i]):
                continue
            gains = [float(area[m & ~covered].sum()) for m in view_masks]
            view_id = int(np.argmax(gains))
            if gains[view_id] > 0:
                proposals.append((gains[view_id], i, view_id))
        best = None
        previous_cost = cost(visits)
        # Cost every feasible candidate before ranking. A raw-gain top-32 cutoff
        # could hide inexpensive nearby alternatives behind large distant views.
        for gain, candidate, view_id in proposals:
            view = HEADINGS[view_id]
            for slot in range(len(visits)+1):
                trial = visits[:slot]+[(candidate, view)]+visits[slot:]
                duration = cost(trial)
                if duration > time_limit+1e-9:
                    budget_rejected_insertions += 1
                    continue
                score = gain/max(1., duration-previous_cost)
                key_rank = candidates[candidate].get('keyRank')
                priority = (score, -(key_rank if key_rank is not None else len(candidates)+1),
                            -duration, -candidate, -slot)
                if best is None or priority > best[0]:
                    best = (priority, trial, candidate, view_id, slot, duration, gain)
        if best is None:
            seed_stop = 'budget-limits-sampled-candidates' if proposals else 'limited-sampled-candidate-pool'
            break
        priority, visits, candidate, view_id, slot, duration, gain = best
        total = float(area[masks[candidate][view_id]].sum())
        decision_trace.append(dict(stage='seed', iteration=len(decision_trace)+1,
            candidateId=candidates[candidate]['id'], viewId=view_id,
            yaw=HEADINGS[view_id][0], pitch=HEADINGS[view_id][1], marginalArea=gain,
            overlapArea=max(0., total-gain), addedSeconds=float(duration-previous_cost),
            estimatedDuration=float(duration), score=float(priority[0]), insertionIndex=slot,
            consideredCandidates=len(proposals), reason='best-marginal-area-per-added-second'))
        covered |= masks[candidate][view_id]
    def trajectory(route):
        sequence = [(0, home_view)]+route+[(0, home_view)]
        legs = []
        for a, b in zip(sequence, sequence[1:]):
            path = nav.path(a[0], b[0])
            if path is None:
                return None
            legs.append((a, b, path))
        distance = sum(float(np.linalg.norm(np.subtract(q, p))) for _, _, path in legs for p, q in zip(path, path[1:]))
        spacing = max(8., distance/64.)
        events, elapsed, leg_records = [(nav.positions[0], home_view, 0., 'start')], 1., []
        for index, (a, b, path) in enumerate(legs):
            began, first_frame = elapsed, len(events)
            turning = _turn(a[1], b[1])
            elapsed += turning
            if turning > 0:
                events.append((path[0], b[1], elapsed, 'turn'))
            leg_distance = 0.
            for p, q in zip(path, path[1:]):
                length = float(np.linalg.norm(np.subtract(q, p)))
                leg_distance += length
                steps = max(1, int(math.ceil(length/spacing)))
                for step in range(1, steps+1):
                    xy = np.asarray(p)+(np.asarray(q)-p)*(step/steps)
                    elapsed += length/steps/options['speed']
                    events.append((xy, b[1], elapsed, 'return' if index == len(legs)-1 else 'transit'))
            if index < len(legs)-1:
                elapsed += 1.
                events.append((path[-1], b[1], elapsed, 'observe'))
            leg_records.append(dict(index=index, fromCandidate=candidates[a[0]]['id'],
                toCandidate=candidates[b[0]]['id'], isReturn=index == len(legs)-1,
                points=[dict(x=float(p[0]), y=float(p[1]), z=float(z)) for p in path],
                startTime=float(began), endTime=float(elapsed), distance=float(leg_distance),
                turnSeconds=float(turning), flightSeconds=float(leg_distance/options['speed']),
                observationSeconds=0. if index == len(legs)-1 else 1.,
                yaw=float(b[1][0]), pitch=float(b[1][1]),
                fromYaw=float(a[1][0]), fromPitch=float(a[1][1]),
                frameIndices=list(range(first_frame, len(events))),
                safeVerified=all(_segment_safe(nav.world, nav.safe, p, q) for p,q in zip(path,path[1:]))))
        events.append((nav.positions[0], home_view, elapsed, 'complete'))
        if elapsed > time_limit+1e-6:
            return None
        return events, elapsed, distance, spacing, leg_records

    def segment_key(leg):
        return (leg['fromCandidate'], leg['toCandidate'], leg['fromYaw'], leg['fromPitch'], leg['yaw'], leg['pitch'])

    def segment_record(leg, observed):
        union = np.zeros(len(area), bool)
        for frame_id in leg['frameIndices']:
            union |= observed[frame_id][1]
        fields = ('fromCandidate', 'toCandidate', 'points', 'distance', 'flightSeconds',
                  'turnSeconds', 'observationSeconds', 'fromYaw', 'fromPitch', 'yaw', 'pitch', 'safeVerified')
        return dict({key:leg[key] for key in fields}, predictedVisibleArea=float(area[union].sum()),
                    visibleCellCount=int(union.sum()), sampledFrames=len(leg['frameIndices']),
                    usedInFinalRoute=False, finalLegIndices=[], finalNewArea=None,
                    coverageMeaning='sampled single-leg visible union; overlaps across legs must not be summed')

    def assess(geometry):
        events = geometry[0]
        union, observed = np.zeros(len(area), bool), []
        for xy, view, _, _ in events:
            pose = Pose(float(xy[0]), float(xy[1]), z, float(view[0]), float(view[1]))
            mask = visibility.mask(pose)[0]
            union |= mask
            observed.append((pose, mask))
        for leg in geometry[4]:
            key = segment_key(leg)
            record = segment_record(leg, observed)
            record['evaluationCount'] = segment_evaluations.get(key, {}).get('evaluationCount', 0)+1
            segment_evaluations[key] = record
        return float(area[union].sum()), union, observed

    geometry = trajectory(visits)
    if geometry is None:
        raise RuntimeError('Internal route budget or safe-return accounting failure')
    assessment = assess(geometry)
    # Refine with full trajectory union, not endpoint score. Candidate translations,
    # visit order and camera headings all change what is seen between stops.
    proposals = []
    for index in range(min(3, max(0, len(visits)-1))):
        trial = list(visits)
        trial[index:index+2] = reversed(trial[index:index+2])
        proposals.append(trial)
    marginal = []
    for candidate, view_masks in enumerate(masks):
        if not np.isfinite(nav.distances[0, candidate]):
            continue
        gains = [float(area[m & ~assessment[1]].sum()) for m in view_masks]
        view_id = int(np.argmax(gains))
        if gains[view_id] > 0 and (candidate, HEADINGS[view_id]) not in visits:
            marginal.append((gains[view_id], candidate, HEADINGS[view_id]))
    for _, candidate, view in sorted(marginal, reverse=True)[:4]:
        choices = [visits[:slot]+[(candidate, view)]+visits[slot:] for slot in range(len(visits)+1)]
        # Keep the geometric cost prefilter conservative, including return and turns.
        trial = min(choices, key=cost)
        if cost(trial) <= time_limit:
            proposals.append(trial)
        elif visits:
            choices = [visits[:slot]+[(candidate, view)]+visits[slot+1:] for slot in range(len(visits))]
            proposals.append(min(choices, key=cost))
    # Offline budget comparisons must evaluate the same proposals regardless
    # of CPU load. Online replanning also has a wall-clock deadline.
    deadline = None if refinement_seconds is None else time.perf_counter() + refinement_seconds
    evaluated, accepted, refinement_trace = 0, 0, []
    for trial in proposals[:7]:
        if deadline is not None and time.perf_counter() > deadline:
            break
        trial_geometry = trajectory(trial)
        if trial_geometry is None:
            continue
        trial_assessment = assess(trial_geometry)
        evaluated += 1
        better = trial_assessment[0] > assessment[0]+1e-9
        same_but_shorter = abs(trial_assessment[0]-assessment[0]) <= 1e-9 and trial_geometry[1] < geometry[1]-1e-9
        refinement_trace.append(dict(accepted=bool(better or same_but_shorter),
            beforeArea=float(assessment[0]), afterArea=float(trial_assessment[0]),
            beforeSeconds=float(geometry[1]), afterSeconds=float(trial_geometry[1]),
            reason='more-trajectory-union' if better else 'same-area-shorter' if same_but_shorter else 'no-improvement'))
        if better or same_but_shorter:
            visits, geometry, assessment = trial, trial_geometry, trial_assessment
            accepted += 1
    events, elapsed, total_distance, sample_spacing, leg_records = geometry
    covered_area, union, observed = assessment
    route_points, frames, cumulative = [], [], np.zeros(len(area), bool)
    for (_, _, when, kind), (pose, mask) in zip(events, observed):
        gain = float(area[mask & ~cumulative].sum())
        cumulative |= mask
        point = dict(pose.public(), time=float(when))
        route_points.append(point)
        frames.append(dict(time=float(when), point=point, pose=pose.public(), kind=kind,
                           newArea=gain, coveredArea=float(area[cumulative].sum()),
                           visibleCells=np.flatnonzero(mask).tolist(),
                           cumulativeVisibleCells=np.flatnonzero(cumulative).tolist()))
    leg_covered = initial.copy()
    for leg in leg_records:
        leg_union = np.zeros(len(area), bool)
        for frame_id in leg['frameIndices']:
            leg_union |= observed[frame_id][1]
        leg['visibleArea'] = float(area[leg_union].sum())
        leg['newArea'] = float(area[leg_union & ~leg_covered].sum())
        leg_covered |= leg_union
        leg['coveredArea'] = float(area[leg_covered].sum())
        key = segment_key(leg)
        # Final-route sampling is authoritative even when the last alternative
        # evaluated before stopping was rejected.
        previous = segment_evaluations.get(key, {})
        record = segment_record(leg, observed)
        record.update(evaluationCount=previous.get('evaluationCount', 0), usedInFinalRoute=True,
                      finalLegIndices=previous.get('finalLegIndices', [])+[leg['index']],
                      finalNewArea=float((previous.get('finalNewArea') or 0.)+leg['newArea']))
        segment_evaluations[key] = record
    final_ids = {candidates[index]['id'] for index, _ in visits}
    for candidate in candidates:
        candidate['routeSelected'] = candidate['id'] in final_ids
    for decision in decision_trace:
        decision['retainedInFinalRoute'] = decision['candidateId'] in final_ids
    return dict(points=route_points, frames=frames, visibleCells=np.flatnonzero(union).tolist(),
                duration=float(elapsed), distance=float(total_distance), coveredArea=covered_area,
                coverage=covered_area/float(area.sum()), returnIncluded=True,
                budget=budget, status='preview-ready', predictionOnly=True,
                actualObservedArea=0., visits=len(visits), sampleSpacing=sample_spacing,
                legs=leg_records, decisionTrace=decision_trace, refinementTrace=refinement_trace,
                candidateSegments=list(segment_evaluations.values()),
                initialObservationSeconds=1., initialObservedArea=float(area[initial].sum()),
                visitOrder=[dict(candidateId=candidates[i]['id'], yaw=view[0], pitch=view[1]) for i,view in visits],
                scoreMeaning='new sampled ground area / max(1 second, added closed-tour time); key rank breaks exact score ties',
                method='budgeted insertion seed + native-safe shortcuts + sampled trajectory-union refinement',
                trajectoryAlternativesEvaluated=evaluated, trajectoryRefinementsAccepted=accepted,
                offlineComputeExcludedFromBudget=True,
                stopReason=seed_stop, budgetRejectedInsertions=budget_rejected_insertions,
                budgetRemaining=None if budget is None else float(budget-elapsed),
                optimal=False, turnRate=60., observationSeconds=1.)


def _empty_route(budget, status):
    return dict(points=[], frames=[], visibleCells=[], duration=0., distance=0., coveredArea=0.,
                coverage=0., returnIncluded=True, budget=budget, status=status,
                predictionOnly=True, actualObservedArea=0., visits=0, optimal=False,
                stopReason=status, budgetRemaining=budget, offlineComputeExcludedFromBudget=True,
                legs=[], candidateSegments=[], decisionTrace=[], refinementTrace=[], visitOrder=[],
                initialObservationSeconds=0., initialObservedArea=0.)


def _candidate_view(visibility, position, z, identifier):
    x, y = position
    views, masks = [], []
    union = np.zeros(len(visibility.points), bool)
    eligible_union = union.copy()
    for yaw, pitch in HEADINGS:
        pose = Pose(float(x), float(y), z, yaw, pitch)
        visible, eligible, _ = visibility.mask(pose)
        masks.append(visible)
        union |= visible
        eligible_union |= eligible
        views.append(dict(yaw=yaw, pitch=pitch, visibleCells=np.flatnonzero(visible).tolist()))
    return (dict(id=identifier, x=float(x), y=float(y), z=z,
                 visibleCells=np.flatnonzero(union).tolist(), views=views),
            masks, union, eligible_union)


def _gap_proposals(nav, positions, visibility, opportunity, area, spacing):
    """Spread a small number of safe samples around poorly represented ground."""
    free = np.flatnonzero(nav.free)
    if not len(free) or not positions:
        return []
    # Retain initial P and enforce separation so orientation count cannot masquerade
    # as position opportunity. All proposals are conservative safe navigation nodes.
    old_distances = cKDTree(np.asarray(positions)).query(nav.xy[free])[0]
    free = free[old_distances >= max(4., spacing*.25)]
    gaps = np.flatnonzero(visibility.known & (opportunity <= 1))
    if not len(free) or not len(gaps):
        return []
    tree = cKDTree(nav.xy[free])
    distances, nearest = tree.query(visibility.points[gaps, :2])
    close = distances <= visibility.camera.max_range
    scores = np.bincount(nearest[close], weights=area[gaps[close]]/(1+opportunity[gaps[close]]), minlength=len(free))
    selected = []
    for index in np.argsort(scores)[::-1]:
        if scores[index] <= 0:
            break
        node = int(free[index])
        if all(np.linalg.norm(nav.xy[node]-nav.xy[old]) >= max(6., spacing*.5) for old in selected):
            selected.append(node)
        if len(selected) >= 8:
            break
    return selected


def build_prediction(world, options=None, progress=None):
    """Build independent, budgeted fixed-altitude route previews. No side effects."""
    began = time.perf_counter()
    _validate_world(world)
    settings = _options(options)
    datum = float(np.median(world.ground[np.isfinite(world.ground)]))
    sample_stride = _stride(world, settings['cellSize'], MAX_TARGET_SAMPLES)
    display_stride = _stride(world, max(world.resolution, 1.), MAX_DISPLAY_CELLS)
    cells = _cells(world, sample_stride)
    area = np.array([c['area'] for c in cells])
    display = _display(world, display_stride)
    masks = [_preview_route_mask(world, datum+height, settings['clearance']) for height in settings['heights']]
    common = np.logical_and.reduce(masks)
    if 'start' in settings:
        start = settings['start']
        if not _segment_safe(world, common, start, start):
            raise ValueError('Requested start is not safe at every selected height')
    else:
        yy, xx = np.nonzero(common)
        if len(xx):
            centre = np.argmin((xx+.5-world.w/2)**2+(yy+.5-world.h/2)**2)
            start = [float(world.bounds[0]+(xx[centre]+.5)*world.resolution),
                     float(world.bounds[1]+(yy[centre]+.5)*world.resolution)]
        else:
            start = None
        # Prefer a common conservative navigation-cell centre. The nearest native
        # safe speck alone can be isolated from the graph used for route previews.
        nav_stride = _stride(world, max(2., world.resolution), MAX_NAV_CELLS)
        anchors = [[world.bounds[0]+(x+nav_stride/2)*world.resolution,
                    world.bounds[1]+(y+nav_stride/2)*world.resolution]
                   for x, y, X, Y in _blocks(world, nav_stride)
                   if X-x == nav_stride and Y-y == nav_stride and np.all(common[y:Y, x:X])]
        if anchors:
            centre = (np.asarray(world.bounds[:2])+world.bounds[2:])/2
            start = list(map(float, min(anchors, key=lambda xy: np.linalg.norm(np.asarray(xy)-centre))))
    visibility = _Visibility(world, cells, datum, settings, reviewed_ground=True)
    optical_check = None
    if not settings['cameraOcclusion']:
        optical_check = _Visibility(world, cells, datum, dict(settings, cameraOcclusion=True), reviewed_ground=True)
    layers = []
    for layer_index, (height, safe) in enumerate(zip(settings['heights'], masks)):
        if progress:
            progress(dict(stage='height', height=height, completed=layer_index, total=len(masks)))
        z = datum+height
        nav = _Navigation(world, safe)
        route_start_available = start is not None and nav.anchor(start) is not None
        inspection_start = start
        if not route_start_available:
            # Opportunity is an independent property of each layer, even when
            # another layer makes a shared route start impossible.
            available = np.flatnonzero(nav.free)
            if len(available):
                centre = (np.asarray(world.bounds[:2])+world.bounds[2:])/2
                nearest = available[np.argmin(np.linalg.norm(nav.xy[available]-centre, axis=1))]
                inspection_start = nav.xy[nearest].tolist()
        nodes, positions, spacing = nav.candidates(inspection_start, settings['spacing']) if inspection_start is not None else ([], [], settings['spacing'])
        safe_cells = [i for i, (x, y, X, Y) in enumerate(_blocks(world, display_stride)) if np.all(safe[y:Y, x:X])]
        candidates, view_masks = [], []
        opportunity, eligible_counts = np.zeros(len(cells), int), np.zeros(len(cells), int)
        layer_union = np.zeros(len(cells), bool)
        for i, position in enumerate(positions):
            candidate, these_masks, union, eligible_union = _candidate_view(visibility, position, z, i)
            opportunity += union
            eligible_counts += eligible_union
            layer_union |= union
            view_masks.append(these_masks)
            candidate['sampling'] = 'initial'
            candidates.append(candidate)
            if progress and i % 20 == 0:
                progress(dict(stage='candidates', height=height, completed=i, total=len(positions)))
        initial_count = len(candidates)
        initial_opportunity = opportunity.copy()
        initial_union_area = float(area[layer_union].sum())
        attempted, accepted, adaptive_trials = 0, 0, []
        for node in _gap_proposals(nav, positions, visibility, opportunity, area, spacing):
            if len(candidates) >= MAX_CANDIDATES:
                break
            attempted += 1
            position = nav.xy[node].tolist()
            candidate, these_masks, union, eligible_union = _candidate_view(visibility, position, z, len(candidates))
            new_area = float(area[union & ~layer_union].sum())
            scarce_area = float(area[union & (opportunity <= 1)].sum())
            retain = new_area > 0 or scarce_area > 0
            adaptive_trials.append(dict(x=float(position[0]), y=float(position[1]), z=float(z),
                accepted=bool(retain), candidateId=candidate['id'] if retain else None,
                reason='new-visible-ground' if new_area > 0 else 'extra-scarce-opportunity' if retain else 'no-new-or-scarce-coverage',
                newArea=new_area, scarceArea=scarce_area, visibleArea=float(area[union].sum()),
                beforeVisibleArea=float(area[layer_union].sum()),
                afterVisibleArea=float(area[layer_union | union].sum()) if retain else float(area[layer_union].sum()),
                beforeLowOpportunityArea=float(area[visibility.known & (opportunity <= 1)].sum()),
                afterLowOpportunityArea=float(area[visibility.known & ((opportunity+union) <= 1)].sum()) if retain else float(area[visibility.known & (opportunity <= 1)].sum())))
            if new_area <= 0 and scarce_area <= 0:
                continue
            accepted += 1
            candidate.update(sampling='adaptive-gap', marginalArea=new_area, scarceArea=scarce_area)
            candidates.append(candidate)
            view_masks.append(these_masks)
            nodes.append(node)
            positions.append(position)
            opportunity += union
            eligible_counts += eligible_union
            layer_union |= union
        sampling = dict(initialCount=initial_count, adaptiveCount=accepted, adaptiveTrials=attempted,
                        initialVisibleArea=initial_union_area, finalVisibleArea=float(area[layer_union].sum()),
                        maxCandidates=MAX_CANDIDATES, adaptiveTrialCap=8,
                        method='area-weighted low-opportunity gaps to separated conservative safe nodes',
                        countMeaning='unique sampled positions; counts depend on candidate sampling density')
        current = visibility.public(Pose(*inspection_start, z, settings['yaw'], settings['pitch'])) if inspection_start is not None else None
        if current is not None:
            current['safe'] = True
        selection = dict(selectedIds=[], ranked=[], coveredArea=0., hardDeletion=False,
                         method='no-safe-start-for-key-view-selection')
        if candidates and route_start_available:
            if progress:
                progress(dict(stage='route', height=height, completed=layer_index, total=len(masks)))
            nav.prepare(nodes, positions)
            reachable = np.isfinite(nav.distances[0])
            for candidate, connected in zip(candidates, reachable):
                candidate['reachableFromStart'] = bool(connected)
            selection = _complementary_candidates(candidates, view_masks, area, nav, settings)
            route = _route(nav, candidates, view_masks, visibility, area, settings, z)
            route['reachableCandidates'] = int(reachable.sum())
            if route['stopReason'] == 'limited-sampled-candidate-pool' and not reachable.all():
                route['stopReason'] = 'limited-candidate-pool-in-start-safe-component'
        else:
            reachable = np.zeros(len(candidates), bool)
            for candidate in candidates:
                candidate.update(reachableFromStart=False, keySelected=False, keyRank=None, routeSelected=False)
            route = _empty_route(settings['budget'], 'no-common-safe-start' if start is None else 'no-safe-navigation-connector')
        for candidate in candidates:
            candidate['visibleArea'] = float(area[candidate['visibleCells']].sum())
            candidate['visibleCount'] = len(candidate['visibleCells'])
            for view in candidate['views']:
                view['visibleArea'] = float(area[view['visibleCells']].sum())
        reachable_opportunity = np.zeros(len(cells), int)
        for candidate in candidates:
            if candidate['reachableFromStart']:
                reachable_opportunity[candidate['visibleCells']] += 1
        analysis = dict(schema=1, initialOpportunity=initial_opportunity.tolist(),
            opportunityBins=_opportunity_bins(opportunity, visibility.known, area),
            initialOpportunityBins=_opportunity_bins(initial_opportunity, visibility.known, area),
            reachableOpportunity=reachable_opportunity.tolist(),
            reachableOpportunityBins=_opportunity_bins(reachable_opportunity, visibility.known, area),
            adaptiveTrials=adaptive_trials, keySelection=selection,
            candidateSegments=route['candidateSegments'],
            navigation=dict(graphNodes=int(nav.graph.shape[0]), freeNodes=int(np.count_nonzero(nav.free)),
                undirectedEdges=int(nav.graph.nnz//2), checkedCandidateSegments=len(route['candidateSegments']),
                resolution=float(nav.step),
                meaning='Conservative four-neighbour grid, followed by native-mask checked shortcuts; candidate segments are actually evaluated route alternatives.'),
            visibilityMatrix=dict(format='sparse-candidate-visibleCells', rows=len(candidates),
                columns=len(cells), directionCount=len(HEADINGS),
                nonzero=int(opportunity.sum()),
                meaning='Each row unions sampled yaw/pitch views at one P and counts that position once; a current 120-degree FoV uses only one selected camera view.',
                zeroMeaning='No sampled P/heading currently predicts visibility; not proof of permanent unobservability.',
                unknownMeaning='Unknown sampled target geometry is separate from known geometry with zero sampled opportunity.',
                reachableMeaning='Counts only P connected to this height layer route start under the conservative navigation mask.'),
            evaluation=dict(cameraOcclusion=settings['cameraOcclusion'],
                method=('range + camera rectilinear FoV + native-heightfield line of sight with independently reviewed optical floor'
                        if settings['cameraOcclusion'] else 'range + camera rectilinear FoV on known ground; camera occlusion disabled'),
                nativeResolution=float(world.resolution), sampleResolution=sample_stride*world.resolution,
                maxRange=settings['maxRange'], hfov=settings['hfov'],
                cameraWidth=int(visibility.camera.width), cameraHeight=int(visibility.camera.height)),
            stopMeaning='A finite candidate/heading heuristic and time budget, not proof that the whole scene is observable.')
        fraction = np.divide(opportunity, eligible_counts, out=np.zeros(len(cells)), where=eligible_counts > 0)
        if optical_check is not None:
            # Score precisely the selected poses and headings without changing the route.
            checked = np.zeros(len(cells), bool)
            for frame in route['frames']:
                checked |= optical_check.mask(Pose(**frame['pose']))[0]
            checked_area = float(area[checked].sum())
            route['occlusionCheck'] = dict(visibleCells=np.flatnonzero(checked).tolist(),
                                          coveredArea=checked_area, coverage=checked_area/float(area.sum()))
            optical_check.cache.clear()
        layers.append(dict(height=height, z=z, safeCells=safe_cells, candidates=candidates,
                           opportunity=opportunity.tolist(), eligibleCounts=eligible_counts.tolist(),
                           opportunityFraction=fraction.tolist(), visibleUnion=np.flatnonzero(layer_union).tolist(),
                           effectiveSpacing=spacing, navigationResolution=nav.step, currentView=current,
                           inspectionStart=inspection_start, candidateCount=len(candidates),
                           reachableCandidateCount=int(reachable.sum()),
                           sampling=sampling, analysis=analysis,
                           safeArea=float(safe.sum()*world.resolution**2), route=route))
        # Ray arrays have no use after a fixed-height comparison is complete.
        visibility.cache.clear()
    result = dict(schema=1, predictionOnly=True, actualObservedArea=0.,
                  world=dict(name=world.name, source=world.metadata.get('source', 'heightfield'),
                             bounds=list(map(float, world.bounds)), resolution=float(world.resolution),
                             width=world.w, height=world.h, groundDatum=datum, rowOrder='south-to-north'),
                  options=settings, start=start, displayGrid=display, cells=cells, layers=layers,
                  targetArea=float(area.sum()), knownTargetArea=float(sum(c['knownArea'] for c in cells)),
                  sampledKnownTargetArea=float(sum(c['area'] for c in cells if c['known'])),
                  roiArea=float(world.w*world.h*world.resolution**2),
                  excludedArea=float((world.w*world.h-np.count_nonzero(world.target))*world.resolution**2),
                  mapScope='existing calibrated candidate-ground mask; non-ground columns excluded without full semantic/tree-understory certification',
                  effectiveCellSize=sample_stride*world.resolution,
                  computationSeconds=time.perf_counter()-began,
                  opportunityMeaning='Visible unique candidate positions / geometrically eligible local candidate positions; not a probability.',
                  limitations=[
                      'Prediction only: actualObservedArea remains zero; no flight or target search is performed.',
                      '2.5D obstacle heights cannot represent underpasses, overhangs, interiors or canopy gaps.',
                      'Area denominator exactly sums native target cells; visibility samples one native ground point per aggregate block.',
                      'Candidate ground is the existing target mask, not all outdoor ground: raised/non-ground columns can exclude tree understory as well as buildings.',
                      'Known and unknown target members of a sampled block have separate representatives and exact native areas. Unknown obstacle heights are never free space.',
                      'Ground evidence G and obstacle occupancy H are distinct: a finite measured H permits safe airspace above it even when its ground classification is uncertain.',
                      ('Optical rays use registered ground elevations in independently corroborated open 0.5 m cells. Other columns retain the native H, including unresolved low obstacles. Sub-cell relief is unresolved. Flight clearance uses native H and execution margins.'
                       if settings['cameraOcclusion'] else 'Camera occlusion is disabled for planning. Known ground in range and frame counts toward the geometric forecast. The route occlusionCheck repeats the original optical test at the saved poses. Navigation and return clearance still use the obstacle map.'),
                      'Coarse conservative navigation can omit narrow corridors; budgeted insertion is a heuristic, not an optimum.',
                      'Continuous safe route segments are checked; camera visibility is sampled along the route and does not certify every instant.',
                      'Altitudes are above one median finite ground datum; each height has an independent route, without takeoff or inter-height transfer.',
                      'Camera coverage uses range and rectilinear FoV only; it makes no detection, GSD or recognition claim.'
                  ])
    if progress:
        progress(dict(stage='complete', completed=len(layers), total=len(layers)))
    return result


def evaluate_view(world, result, layer_index=0, poseoroptions=None):
    """Evaluate an arbitrary inspectable view against the same sampled A and native H."""
    if isinstance(layer_index, bool) or not isinstance(layer_index, (int, np.integer)) or not 0 <= layer_index < len(result['layers']):
        raise ValueError('Invalid prediction height layer')
    layer = result['layers'][int(layer_index)]
    value = poseoroptions or {}
    if isinstance(value, Pose):
        value = value.public()
    if not isinstance(value, dict):
        raise ValueError('pose must be an object')
    fallback = layer.get('inspectionStart') or result.get('start') or [(world.bounds[0]+world.bounds[2])/2, (world.bounds[1]+world.bounds[3])/2]
    if 'candidate' in value:
        identifier = value['candidate']
        if isinstance(identifier, bool) or not isinstance(identifier, (int, np.integer)):
            raise ValueError('candidate must be an integer candidate id')
        candidate = next((c for c in layer['candidates'] if c['id'] == identifier), None)
        if candidate is None:
            raise ValueError('Unknown candidate for selected height layer')
        if 'x' in value or 'y' in value:
            raise ValueError('Choose either a candidate id or explicit x/y coordinates')
        fallback = [candidate['x'], candidate['y']]
    x = _number(value.get('x', fallback[0]), 'x', world.bounds[0], world.bounds[2]-1e-9)
    y = _number(value.get('y', fallback[1]), 'y', world.bounds[1], world.bounds[3]-1e-9)
    yaw = _number(value.get('yaw', result['options']['yaw']), 'yaw', -360, 360) % 360
    pitch = _number(value.get('pitch', result['options']['pitch']), 'pitch', -90, 0)
    if 'z' in value and abs(_number(value['z'], 'z', -1e7, 1e7)-layer['z']) > 1e-6:
        raise ValueError('View altitude must match its selected fixed-height layer')
    pose = Pose(x, y, layer['z'], yaw, pitch)
    visibility = _Visibility(world, result['cells'], result['world']['groundDatum'], result['options'],
                             reviewed_ground=True)
    output = visibility.public(pose)
    safe = _preview_route_mask(world, layer['z'], result['options']['clearance'])
    output['safe'] = bool(_segment_safe(world, safe, [x, y], [x, y]))
    output['predictionOnly'] = True
    return output

import json
import unittest
from types import SimpleNamespace

import numpy as np

from .m1.camera_fov import Camera, Pose
from .planner import Config, Planner
from .prediction import (build_prediction, evaluate_view, _geometry,
                         _safe_mask, _segment_safe, MAX_CANDIDATES,
                         _complementary_candidates, _route, HEADINGS, _ray_world, optical_ground_los)
from .search_targets import configure_navigation
from .world import World


def flat_world(width=40, height=40, datum=0.):
    surface = np.full((height, width), datum, dtype=float)
    return World([0., 0., float(width), float(height)], 1., surface, surface.copy(),
                 np.ones_like(surface, bool), 'test', metadata={'source': 'synthetic'})


class PredictionTests(unittest.TestCase):
    def test_segment_at_terminal_grid_corner_stops_at_the_endpoint(self):
        world = flat_world(10, 10)
        safe = np.ones((10, 10), bool)
        a, b = [6.5, 2.5], [4., 5.]
        safe[7, 1] = False  # The infinite continuation would reach this cell.
        for left, right in ((a, b), (b, a)):
            self.assertTrue(_segment_safe(world, safe, left, right))
        for x, y in ((3, 4), (3, 5), (4, 4), (4, 5)):
            with self.subTest(terminal=(x, y)):
                safe[y, x] = False
                self.assertFalse(_segment_safe(world, safe, a, b))
                self.assertFalse(_segment_safe(world, safe, b, a))
                safe[y, x] = True
        # Corner (5,4) is strictly between a and b. Its side cell is touched
        # only at the crossing, so a centre sample alone would miss it.
        safe[4, 5] = False
        self.assertFalse(_segment_safe(world, safe, a, b))
        self.assertFalse(_segment_safe(world, safe, b, a))

    def test_registered_floor_can_be_seen_but_intervening_and_unresolved_returns_still_occlude(self):
        world = flat_world(20, 20, .1875)
        world.surface[:] = 1.
        world.reviewed_optical_upper = np.full_like(world.surface, .48)
        world.reviewed_optical_upper[11, 9] = np.nan
        world.surface[11, 9] = .23  # Independent returns could not resolve this low obstacle.
        world.surface[13, 7] = 7.
        world.reviewed_optical_upper[13, 7] = np.nan
        world.surface[12, 9] = .23
        world.reviewed_optical_upper[12, 9] = np.nan
        world.known[11, 8] = False
        world.surface[11, 8] = np.nan
        original = world.surface.copy()
        targets = np.array([[7.5, 11.5, .1875], [9.5, 11.5, .1875], [8.5, 11.5, .1875]])
        here = [7.5, 11.5, 10.]
        strict = _ray_world(world)
        reviewed = _ray_world(world, reviewed_ground=True)
        self.assertFalse(optical_ground_los(strict, here, targets[:1])[0][0])
        self.assertTrue(optical_ground_los(reviewed, here, targets[:1])[0][0])
        self.assertFalse(optical_ground_los(reviewed, here, [[7.5, 11.5, .05]])[0][0])
        self.assertFalse(optical_ground_los(reviewed, [9.5, 11.5, 10.], targets[1:2])[0][0])
        self.assertTrue(optical_ground_los(reviewed, [8.5, 11.5, 10.], targets[2:])[1][0])
        self.assertFalse(optical_ground_los(reviewed, [7.5, 17.5, 10.], targets[:1])[0][0])
        # A shallow ray clears the verified measured floor, while an unresolved
        # 4 cm step in an intervening column still intercepts a lower ray.
        self.assertTrue(optical_ground_los(reviewed, [1.5, 11.5, 1.5], targets[:1])[0][0])
        self.assertFalse(optical_ground_los(reviewed, [5.5, 12.5, .35], [[10.5, 12.5, .1875]])[0][0])
        result = build_prediction(world, dict(heights=[10], budget=15, cellSize=1))
        self.assertGreater(result['layers'][0]['route']['coveredArea'], 0.)
        self.assertEqual(result['actualObservedArea'], 0.)
        view = evaluate_view(world, result, 0, dict(x=7.5, y=11.5, pitch=-90))
        target = next(c['id'] for c in result['cells'] if c['x'] == 7.5 and c['y'] == 11.5)
        self.assertIn(target, view['visibleCells'])
        np.testing.assert_array_equal(world.surface, original)

    def test_atlas_preview_uses_execution_clearance_and_measured_visibility(self):
        world = flat_world(44, 40)
        world.metadata.update(source='atlas', calibrated=True)
        world.surface[16:25, 20] = 12.
        world.target[16:25, 20] = False
        world.calibration_labels = np.where(world.target, 1, 2)
        original = world.surface.copy()
        home = Pose(10.5, 20.5, 20.)
        planner = Planner(world, Camera(), Config(clearance=3.), home)
        configure_navigation(SimpleNamespace(world=world, planner=planner))
        result = build_prediction(world, dict(heights=[20], clearance=3, cellSize=1,
                                              spacing=12, budget=60, start=[home.x, home.y]))
        layer = result['layers'][0]
        self.assertGreater(layer['route']['visits'], 0)
        for candidate in layer['candidates']:
            xyz = [candidate[k] for k in ('x', 'y', 'z')]
            self.assertTrue(planner.safe_segment(xyz, xyz, 1.), xyz)
        frames = [Pose(**f['pose']).position for f in layer['route']['frames']]
        for a, b in zip(frames, frames[1:]):
            self.assertTrue(planner.safe_segment(a, b, 1.), (a, b))
        for x in (3.5, 16.5):
            with self.subTest(x=x):
                self.assertFalse(evaluate_view(world, result, 0, dict(x=x, y=20.5))['safe'])
        # The sightline clears the measured 12 m wall, below its 18 m navigation height.
        target = next(c['id'] for c in result['cells'] if c['x'] == 38.5 and c['y'] == 20.5)
        view = evaluate_view(world, result, 0, dict(x=14.5, y=20.5, yaw=90, pitch=-38))
        self.assertIn(target, view['visibleCells'])
        np.testing.assert_array_equal(world.surface, original)

    def test_heading_and_range_are_separate_from_occlusion(self):
        world = flat_world()
        result = build_prediction(world, dict(heights=[10], budget=5, spacing=20, cellSize=1,
                                             hfov=60, maxRange=25, start=[20.5, 20.5]))
        north = evaluate_view(world, result, 0, dict(yaw=0, pitch=-30))
        south = evaluate_view(world, result, 0, dict(yaw=180, pitch=-30))
        target = next(c['id'] for c in result['cells'] if c['x'] == 20.5 and c['y'] == 34.5)
        self.assertIn(target, north['visibleCells'])
        self.assertIn(target, south['outOfViewCells'])
        self.assertNotIn(target, south['blockedCells'])
        distant = next(c['id'] for c in result['cells'] if c['x'] == .5 and c['y'] == .5)
        self.assertIn(distant, north['outsideRangeCells'])
        candidate = result['layers'][0]['candidates'][-1]
        view = evaluate_view(world, result, 0, dict(candidate=candidate['id']))
        self.assertEqual(view['pose']['x'], candidate['x'])
        with self.assertRaises(ValueError):
            evaluate_view(world, result, 0, dict(candidate=99999))

    def test_building_shadow_changes_when_viewpoint_moves(self):
        world = flat_world(64, 40)
        world.surface[10:30, 28:36] = 24
        world.target[10:30, 28:36] = False
        result = build_prediction(world, dict(heights=[15], budget=5, cellSize=1, start=[12.5, 20.5]))
        cell = next(c['id'] for c in result['cells'] if c['x'] == 44.5 and c['y'] == 20.5)
        hidden = evaluate_view(world, result, 0, dict(x=12.5, y=20.5, yaw=90, pitch=-30))
        visible = evaluate_view(world, result, 0, dict(x=52.5, y=20.5, yaw=270, pitch=-60))
        self.assertIn(cell, hidden['blockedCells'])
        self.assertIn(cell, visible['visibleCells'])

    def test_ignore_camera_occlusion_replans_and_rescores_the_same_safe_route(self):
        world = flat_world(64, 40)
        world.surface[10:30, 28:36] = 24.
        world.target[10:30, 28:36] = False
        world.known[21, 45] = False
        options = dict(heights=[15], budget=60, cellSize=1, maxRange=40, hfov=90, start=[12.5, 20.5])
        baseline = build_prediction(world, options)
        experiment = build_prediction(world, dict(options, cameraOcclusion=False))
        before, after = baseline['layers'][0], experiment['layers'][0]
        self.assertEqual(before['safeCells'], after['safeCells'])
        self.assertEqual(baseline['cells'], experiment['cells'])
        cells = {(c['x'], c['y']): c['id'] for c in experiment['cells']}
        pose = dict(x=12.5, y=20.5, yaw=90, pitch=-30)
        regular_view = evaluate_view(world, baseline, 0, pose)
        no_occlusion = evaluate_view(world, experiment, 0, pose)
        hidden = cells[44.5, 20.5]
        self.assertIn(hidden, regular_view['blockedCells'])
        self.assertIn(hidden, no_occlusion['visibleCells'])
        self.assertEqual(no_occlusion['blockedCells'], [])
        self.assertIn(cells[45.5, 21.5], no_occlusion['unknownCells'])
        self.assertNotIn(cells[45.5, 21.5], no_occlusion['visibleCells'])
        self.assertIn(cells[61.5, 20.5], no_occlusion['outsideRangeCells'])
        self.assertNotIn(hidden, evaluate_view(world, experiment, 0, dict(pose, yaw=270))['visibleCells'])
        self.assertFalse(evaluate_view(world, experiment, 0, dict(x=30.5, y=20.5))['safe'])
        route = after['route']
        expected = set()
        for frame in route['frames']:
            expected.update(evaluate_view(world, baseline, 0, frame['pose'])['visibleCells'])
        self.assertEqual(set(route['occlusionCheck']['visibleCells']), expected)
        self.assertTrue(expected.issubset(route['visibleCells']))
        self.assertEqual(route['occlusionCheck']['coveredArea'], sum(baseline['cells'][i]['area'] for i in expected))
        self.assertEqual(route['occlusionCheck']['coverage'], route['occlusionCheck']['coveredArea']/baseline['targetArea'])
        self.assertTrue(route['returnIncluded'])
        self.assertEqual(experiment['actualObservedArea'], 0.)
        for bad_value in ('false', 0, None):
            with self.subTest(bad_value=bad_value), self.assertRaisesRegex(ValueError, 'cameraOcclusion'):
                build_prediction(world, dict(options, cameraOcclusion=bad_value))

    def test_native_unknown_blocks_rays_and_navigation(self):
        world = flat_world(48, 32)
        world.surface[:, 24] = np.nan
        result = build_prediction(world, dict(heights=[12], budget=35, cellSize=2, start=[12.5, 16.5]))
        layer = result['layers'][0]
        inspected = evaluate_view(world, result, 0, dict(x=12.5, y=16.5, yaw=90, pitch=-30))
        self.assertTrue(inspected['unknownCells'])
        self.assertFalse(any(result['cells'][i]['x'] > 24 for i in inspected['visibleCells']))
        self.assertTrue(all(p['x'] < 24 for p in layer['route']['points']))
        unsafe = evaluate_view(world, result, 0, dict(x=24.5, y=16.5))
        self.assertFalse(unsafe['safe'])
        for candidate in layer['candidates']:
            self.assertGreater(abs(candidate['x']-24.5), 3)

    def test_unknown_ground_evidence_does_not_erase_known_obstacle_height(self):
        world = flat_world(48, 32)
        world.known[:, 24] = False
        result = build_prediction(world, dict(heights=[12], budget=20, cellSize=1, start=[12.5, 16.5]))
        view = evaluate_view(world, result, 0, dict(x=12.5, y=16.5, yaw=90, pitch=-30))
        self.assertTrue(any(result['cells'][i]['x'] > 24 for i in view['visibleCells']))
        self.assertFalse(any(result['cells'][i]['x'] == 24.5 for i in view['visibleCells']))
        above = evaluate_view(world, result, 0, dict(x=24.5, y=16.5))
        self.assertTrue(above['safe'])
        safe = _safe_mask(world, 12, 3)
        self.assertTrue(_segment_safe(world, safe, [12.5, 16.5], [35.5, 16.5]))

    def test_area_union_positions_and_return_budget(self):
        world = flat_world(48, 40)
        world.target[::3, ::2] = False
        world.known[8, 8] = False
        result = build_prediction(world, dict(heights=[12], budget=30, spacing=10, cellSize=3,
                                             speed=3, start=[24.5, 20.5]))
        layer, route = result['layers'][0], result['layers'][0]['route']
        self.assertEqual(result['targetArea'], float(world.target.sum()))
        self.assertEqual(sum(c['area'] for c in result['cells']), float(world.target.sum()))
        self.assertLess(result['knownTargetArea'], result['targetArea'])
        union = set().union(*(set(frame['visibleCells']) for frame in route['frames']))
        self.assertEqual(union, set(route['visibleCells']))
        self.assertEqual(route['coveredArea'], sum(result['cells'][i]['area'] for i in union))
        self.assertLessEqual(route['duration'], 30)
        self.assertEqual(route['points'][0]['x'], route['points'][-1]['x'])
        self.assertEqual(route['points'][0]['y'], route['points'][-1]['y'])
        self.assertEqual(route['frames'][-1]['cumulativeVisibleCells'], route['visibleCells'])
        self.assertEqual(result['actualObservedArea'], 0)
        self.assertLessEqual(len(layer['candidates']), MAX_CANDIDATES)
        for cell_id in range(len(result['cells'])):
            count = sum(cell_id in c['visibleCells'] for c in layer['candidates'])
            self.assertEqual(count, layer['opportunity'][cell_id])
            self.assertLessEqual(count, layer['eligibleCounts'][cell_id])
        safe = _safe_mask(world, layer['z'], 3)
        for a, b in zip(route['points'], route['points'][1:]):
            self.assertTrue(_segment_safe(world, safe, [a['x'], a['y']], [b['x'], b['y']]))
            self.assertLessEqual(a['time'], b['time'])
        # Includes translation, camera yaw/pitch slew, every stop and initial observation.
        points = route['points']
        distance = sum(np.hypot(a['x']-b['x'], a['y']-b['y']) for a, b in zip(points, points[1:]))
        turning = sum((abs((a['yaw']-b['yaw']+180) % 360-180)+abs(a['pitch']-b['pitch']))/60
                      for a, b in zip(points, points[1:]))
        self.assertAlmostEqual(route['duration'], distance/3+turning+1+route['visits'])
        json.dumps(result, allow_nan=False)

    def test_ground_datum_and_fixed_heights_never_mix(self):
        world = flat_world(32, 32, datum=100)
        result = build_prediction(world, dict(heights=[10, 20], budget=15, cellSize=4))
        self.assertEqual(result['world']['groundDatum'], 100)
        for layer in result['layers']:
            self.assertEqual(layer['z'], 100+layer['height'])
            self.assertTrue(all(p['z'] == layer['z'] for p in layer['route']['points']))
            self.assertTrue(all(p['z'] == layer['z'] for p in layer['candidates']))
        with self.assertRaises(ValueError):
            evaluate_view(world, result, 0, dict(z=120))

    def test_layer_opportunity_survives_missing_common_start(self):
        world = flat_world(24, 24)
        world.surface[:] = 12
        result = build_prediction(world, dict(heights=[10, 30], budget=10, cellSize=4))
        self.assertIsNone(result['start'])
        self.assertFalse(result['layers'][0]['candidates'])
        self.assertTrue(result['layers'][1]['candidates'])
        self.assertEqual(result['layers'][1]['route']['status'], 'no-common-safe-start')

    def test_gap_refinement_retains_initial_positions_and_discovers_area(self):
        world = flat_world(40, 40)
        result = build_prediction(world, dict(heights=[8], budget=5, spacing=20, cellSize=2,
                                             clearance=1, maxRange=12, start=[20.5, 20.5]))
        layer = result['layers'][0]
        sampling = layer['sampling']
        self.assertGreater(sampling['adaptiveCount'], 0)
        self.assertGreater(sampling['finalVisibleArea'], sampling['initialVisibleArea'])
        self.assertEqual(sampling['initialCount']+sampling['adaptiveCount'], layer['candidateCount'])
        self.assertEqual([c['sampling'] for c in layer['candidates'][:sampling['initialCount']]],
                         ['initial']*sampling['initialCount'])
        self.assertLessEqual(sampling['adaptiveTrials'], 8)
        self.assertEqual(result['roiArea'], result['targetArea']+result['excludedArea'])

    def test_camera_geometry_matches_existing_camera_projection(self):
        rng = np.random.default_rng(31)
        points = rng.uniform(-40, 40, (1000, 3))
        camera = Camera(hfov=120, max_range=30)
        for yaw, pitch in [(0, -45), (60, -60), (180, -90), (300, -30)]:
            pose = Pose(4, 7, 20, yaw, pitch)
            fov, in_range = _geometry(camera, pose, points)
            native, *_ = camera.project(points, pose)
            np.testing.assert_array_equal(fov, native)
            np.testing.assert_array_equal(in_range, np.linalg.norm(points-pose.position, axis=1) <= 30)

    def test_settings_and_unsafe_start_rejected(self):
        world = flat_world(24, 24)
        for options in [dict(heights=[]), dict(heights=[float('nan')]), dict(budget=1),
                        dict(budget=7201), dict(budget=False), dict(budget=float('inf')),
                        dict(speed=True), dict(cellSize=0), dict(heights=list(range(5, 11))),
                        dict(start=[.5, .5])]:
            with self.subTest(options=options), self.assertRaises(ValueError):
                build_prediction(world, options)

    def test_prediction_budget_round_trips_through_json(self):
        world = flat_world(24, 24)
        reference = None
        for budget in (1800., 3600., 7200., None):
            with self.subTest(budget=budget):
                result = build_prediction(world, dict(heights=[12.], budget=budget, cellSize=3))
                saved = json.loads(json.dumps(result, allow_nan=False))
                route = saved['layers'][0]['route']
                self.assertEqual(saved['options']['budget'], budget)
                self.assertEqual(route['budget'], budget)
                self.assertEqual(route['budgetRemaining'], None if budget is None else budget-route['duration'])
                self.assertEqual(route['budgetRejectedInsertions'], 0)
                outcome = (route['points'], route['visibleCells'])
                if reference is None:
                    reference = outcome
                self.assertEqual(outcome, reference)

    def test_unlimited_horizon_can_admit_a_tour_longer_than_two_hours(self):
        surface = np.zeros((4, 36))
        world = World([0., 0., 900., 100.], 25., surface, surface.copy(), np.ones_like(surface, bool))
        positions = [[12.5, 37.5], [812.5, 37.5]]
        nav = SimpleNamespace(world=world, safe=world.target, positions=positions,
                              distances=np.array([[0., 800.], [800., 0.]]),
                              path=lambda a, b: [positions[a], positions[b]])
        masks = [[np.array([i == 1]) for _ in HEADINGS] for i in range(2)]
        def visible(pose):
            hit = np.array([pose.x == positions[1][0]])
            return hit, hit, ~hit
        for budget in (3600., 7200., None):
            with self.subTest(budget=budget):
                route = _route(nav, [dict(id=0), dict(id=1)], masks, SimpleNamespace(mask=visible),
                               np.ones(1), dict(speed=.2, budget=budget, yaw=0., pitch=-45.), 30.)
                self.assertTrue(route['returnIncluded'])
                if budget is None:
                    self.assertGreater(route['duration'], 7200.)
                    self.assertEqual(route['coveredArea'], 1.)
                    self.assertEqual(route['budgetRejectedInsertions'], 0)
                else:
                    self.assertEqual(route['coveredArea'], 0.)
                    self.assertGreater(route['budgetRejectedInsertions'], 0)

    def test_workflow_diagnostics_match_real_geometry_union_and_time(self):
        world = flat_world(48, 40)
        world.surface[:, 25] = np.nan
        result = build_prediction(world, dict(heights=[12], budget=35, spacing=10,
                                             cellSize=2, start=[12.5, 20.5]))
        layer = result['layers'][0]
        analysis, route = layer['analysis'], layer['route']
        area = np.array([cell['area'] for cell in result['cells']])
        self.assertEqual(sum(row['area'] for row in analysis['opportunityBins']), result['targetArea'])
        self.assertGreater(next(row['area'] for row in analysis['opportunityBins'] if row['key']=='unknown'), 0)
        expected = np.zeros(len(area), int)
        for candidate in layer['candidates']:
            if candidate['reachableFromStart']:
                expected[candidate['visibleCells']] += 1
            self.assertAlmostEqual(candidate['visibleArea'], area[candidate['visibleCells']].sum())
        np.testing.assert_array_equal(analysis['reachableOpportunity'], expected)
        self.assertTrue(np.any(expected < np.asarray(layer['opportunity'])))
        self.assertEqual(analysis['visibilityMatrix']['nonzero'], sum(layer['opportunity']))
        self.assertEqual(len(analysis['adaptiveTrials']), layer['sampling']['adaptiveTrials'])
        self.assertEqual(sum(t['accepted'] for t in analysis['adaptiveTrials']), layer['sampling']['adaptiveCount'])
        for trial in analysis['adaptiveTrials']:
            self.assertAlmostEqual(trial['afterVisibleArea']-trial['beforeVisibleArea'], trial['newArea'] if trial['accepted'] else 0)
        self.assertEqual(len(route['legs']), route['visits']+1)
        self.assertTrue(route['legs'][-1]['isReturn'])
        self.assertTrue(all(leg['safeVerified'] for leg in route['legs']))
        safe = _safe_mask(world, layer['z'], result['options']['clearance'])
        self.assertEqual(analysis['navigation']['checkedCandidateSegments'], len(analysis['candidateSegments']))
        self.assertGreater(analysis['navigation']['undirectedEdges'], 0)
        represented = set()
        for segment in analysis['candidateSegments']:
            self.assertTrue(segment['safeVerified'])
            for first, second in zip(segment['points'],segment['points'][1:]):
                self.assertTrue(_segment_safe(world, safe, [first['x'],first['y']], [second['x'],second['y']]))
            if segment['usedInFinalRoute']:
                represented.update(segment['finalLegIndices'])
                for index in segment['finalLegIndices']:
                    self.assertEqual(segment['points'], route['legs'][index]['points'])
                    self.assertEqual(segment['toCandidate'], route['legs'][index]['toCandidate'])
                    self.assertEqual(segment['yaw'], route['legs'][index]['yaw'])
        self.assertEqual(represented, set(range(len(route['legs']))))
        self.assertAlmostEqual(route['initialObservedArea']+sum(leg['newArea'] for leg in route['legs']), route['coveredArea'])
        self.assertAlmostEqual(route['initialObservationSeconds']+sum(leg['endTime']-leg['startTime'] for leg in route['legs']), route['duration'])
        self.assertAlmostEqual(sum(leg['distance'] for leg in route['legs']), route['distance'])
        for leg in route['legs']:
            self.assertAlmostEqual(leg['endTime']-leg['startTime'],
                leg['turnSeconds']+leg['flightSeconds']+leg['observationSeconds'])
        self.assertEqual(sum(frame['newArea'] for frame in route['frames']), route['coveredArea'])
        self.assertEqual({c['id'] for c in layer['candidates'] if c['routeSelected']},
                         {v['candidateId'] for v in route['visitOrder']})
        json.dumps(result, allow_nan=False)

    def test_complementary_selection_keeps_cheaper_substitutes(self):
        candidates = [dict(id=i) for i in range(4)]
        masks = [[np.asarray(v, bool)] for v in [[0,0,0], [1,1,0], [1,1,0], [0,1,1]]]
        nav = SimpleNamespace(distances=np.array([[0,2,30,5]]))
        report = _complementary_candidates(candidates, masks, np.array([4.,4.,4.]), nav, dict(speed=2.))
        self.assertEqual(report['selectedIds'], [1,3])
        rows = {row['candidateId']:row for row in report['ranked']}
        self.assertEqual(rows[3]['marginalArea'], 4.)
        self.assertEqual(rows[3]['overlapArea'], 4.)
        self.assertEqual(rows[2]['reason'], 'redundant-after-selected-union')
        self.assertFalse(report['hardDeletion'])
        self.assertEqual(len(candidates), 4)

    def test_feasible_small_near_gain_survives_over_32_larger_far_views(self):
        # Previously every top-32 raw-area proposal was too far away, hiding P1.
        positions = [[50.,50.], [55.,50.]]+[[200.+i,200.] for i in range(33)]
        xy = np.asarray(positions)
        world = flat_world(256,256)
        nav = SimpleNamespace(world=world, safe=np.ones_like(world.target), positions=positions,
            distances=np.linalg.norm(xy[:,None,:]-xy[None,:,:], axis=2),
            path=lambda a,b:[positions[a],positions[b]])
        candidates = [dict(id=i) for i in range(len(positions))]
        cell_masks = [np.array([False,False]), np.array([True,False])]+[np.array([False,True]) for _ in range(33)]
        masks = [[mask.copy() for _ in HEADINGS] for mask in cell_masks]
        def visible(pose):
            distances = np.linalg.norm(xy-[pose.x,pose.y], axis=1)
            ids = np.flatnonzero(distances < 1e-6)
            mask = cell_masks[int(ids[0])].copy() if len(ids) else np.zeros(2,bool)
            return mask, mask.copy(), np.zeros(2,bool)
        route = _route(nav, candidates, masks, SimpleNamespace(mask=visible), np.array([50.,100.]),
                       dict(speed=1., budget=80., yaw=0., pitch=-45.), 12.)
        self.assertEqual(route['decisionTrace'][0]['candidateId'], 1)
        self.assertEqual(route['coveredArea'], 50.)
        self.assertLessEqual(route['duration'],80.)


if __name__ == '__main__':
    unittest.main()

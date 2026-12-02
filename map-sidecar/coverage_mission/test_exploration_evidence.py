"""Synthetic depth geometry tests; no simulator, vehicle, or RPC is used."""
import json
import unittest

import numpy as np

from .exploration_evidence import ExplorationEvidence
from .m1.camera_fov import Camera, Pose
from .world import World


def flat_world(size=8, resolution=1.):
    z = np.zeros((size, size))
    return World([0., 0., size*resolution, size*resolution], resolution,
                 z.copy(), z.copy(), np.ones_like(z, bool))


def plane_depth(camera, pose, rotation, height=0.):
    """Independent pinhole ray / plane intersection in optical-axis units."""
    y, x = np.indices((camera.height, camera.width))
    pixel = np.stack((x, y, np.ones_like(x))).reshape(3, -1)
    camera_ray = np.linalg.solve(camera.K, pixel)
    world_ray = rotation.T @ camera_ray
    with np.errstate(divide='ignore', invalid='ignore'):
        axial = (height-pose.z)/world_ray[2]
    axial[(axial <= .1) | ~np.isfinite(axial)] = np.nan
    return axial.reshape(camera.height, camera.width)


class ExplorationEvidenceTests(unittest.TestCase):
    def setUp(self):
        self.world = flat_world()
        self.camera = Camera(80, 80)
        self.pose = Pose(4., 4., 10., 0., -90.)
        self.rotation = self.camera.rotation(self.pose)

    def observe(self, evidence, depth, stamp=1, pose=None, rotation=None):
        return evidence.observe(self.camera, self.pose if pose is None else pose,
                                self.rotation if rotation is None else rotation,
                                depth, stamp, float(stamp), self.pose)

    def test_exact_flat_plane_counts_native_cells_and_area_once(self):
        evidence = ExplorationEvidence(self.world)
        depth = plane_depth(self.camera, self.pose, self.rotation)
        result = self.observe(evidence, depth)
        self.assertTrue(result['accepted'])
        self.assertEqual(result['newGroundCells'], 64)
        self.assertEqual(result['newGroundArea'], 64.)
        self.assertTrue(evidence.ground_seen.all())
        self.assertEqual(evidence.metrics()['coverage'], 1.)
        result = self.observe(evidence, depth, stamp=2)
        self.assertEqual(result['newGroundCells'], 0)
        self.assertEqual(evidence.metrics()['coveredArea'], 64.)
        snapshot = evidence.public()
        self.assertEqual(snapshot['grid']['nativeStride'], 1)
        self.assertEqual(snapshot['seenCells'], list(range(64)))
        json.dumps(snapshot, allow_nan=False)

    def test_preview_coarse_cell_never_credits_its_unobserved_native_area(self):
        world = flat_world(10)
        preview = {'cells': [{'id': 0, 'area': 100., 'bounds': [0., 0., 10., 10.]}],
                   'visibleCells': [0], 'coverage': 1.}
        evidence = ExplorationEvidence(world, preview)
        self.assertEqual(evidence.metrics()['coveredArea'], 0.)
        pose = Pose(2., 2., 2., 0., -90.)
        rotation = self.camera.rotation(pose)
        result = self.observe(evidence, plane_depth(self.camera, pose, rotation),
                              pose=pose, rotation=rotation)
        self.assertTrue(result['accepted'])
        expected = np.zeros((10, 10), bool)
        expected[:4, :4] = True
        np.testing.assert_array_equal(evidence.ground_seen.reshape(10, 10), expected)
        self.assertEqual(evidence.metrics()['coveredArea'], 16.)
        self.assertEqual(evidence.metrics()['remainingArea'], 84.)

    def test_roof_depth_never_confirms_hidden_ground_and_blue_is_display_only(self):
        self.world.surface[:] = 3.
        self.world.target[:] = False
        evidence = ExplorationEvidence(self.world)
        result = self.observe(evidence, plane_depth(self.camera, self.pose, self.rotation, 3.))
        self.assertTrue(result['accepted'])
        self.assertFalse(evidence.ground_seen.any())
        self.assertTrue(evidence.top_seen.all())
        self.assertTrue(evidence.blue.all())
        self.assertFalse(evidence.lower_seen.any())
        self.assertEqual(evidence.metrics()['coveredArea'], 0.)
        self.assertEqual(evidence.metrics()['targetArea'], 0.)
        self.assertEqual(set(evidence.states()), {6})
        # A measured lower plane through actual gaps clears blue, even though
        # the height-field prior would still block every ray to that plane.
        self.observe(evidence, plane_depth(self.camera, self.pose, self.rotation), stamp=2)
        self.assertTrue(evidence.lower_seen.all())
        self.assertFalse(evidence.blue.any())
        self.assertFalse(evidence.ground_seen.any())
        self.assertEqual(evidence.metrics()['coveredArea'], 0.)

    def test_actual_depth_does_not_require_dsm_visibility(self):
        self.world.surface[:] = 3.
        evidence = ExplorationEvidence(self.world)
        self.observe(evidence, plane_depth(self.camera, self.pose, self.rotation))
        self.assertTrue(evidence.ground_seen.all())
        self.assertFalse(evidence.top_seen.any())

    def test_unknown_ground_never_becomes_known_from_a_finite_hypothesis(self):
        self.world.surface[2:4, 2:4] = np.nan
        self.world.known[5, 5] = False
        evidence = ExplorationEvidence(self.world)
        self.observe(evidence, plane_depth(self.camera, self.pose, self.rotation))
        self.assertFalse(evidence.ground_seen.reshape(8, 8)[2:4, 2:4].any())
        self.assertFalse(evidence.ground_seen.reshape(8, 8)[5, 5])
        self.assertEqual(evidence.metrics()['targetArea'], 64.)
        self.assertEqual(evidence.metrics()['coveredArea'], 59.)
        self.assertEqual(len(evidence.public()['unknownCells']), 5)

    def test_duplicate_and_regressing_timestamps_do_not_mutate_evidence(self):
        evidence = ExplorationEvidence(self.world)
        depth = plane_depth(self.camera, self.pose, self.rotation)
        large_stamp = 1770000000000000000
        self.assertTrue(evidence.observe(self.camera, self.pose, self.rotation, depth,
                                        large_stamp, 1., self.pose)['accepted'])
        before = evidence.public()
        for stamp in (large_stamp, large_stamp-1):
            result = evidence.observe(self.camera, self.pose, self.rotation, depth,
                                      stamp, 2., self.pose)
            self.assertFalse(result['accepted'])
            self.assertEqual(before, evidence.public())
        self.assertTrue(evidence.observe(self.camera, self.pose, self.rotation, depth,
                                        large_stamp+1, 2., self.pose)['accepted'])
        self.assertEqual(evidence.frames, 2)

    def test_full_camera_rotation_is_authoritative_including_roll(self):
        evidence = ExplorationEvidence(self.world)
        actual_pose = Pose(4., -3., 8., 0., -50.)
        base = self.camera.rotation(actual_pose)
        angle = np.radians(18.)
        roll = np.array([[np.cos(angle), -np.sin(angle), 0.],
                         [np.sin(angle), np.cos(angle), 0.], [0., 0., 1.]])
        rotation = roll @ base
        # Reported yaw/pitch deliberately differs: the frame's 3D rotation wins.
        reported = Pose(actual_pose.x, actual_pose.y, actual_pose.z, 220., 30.)
        depth = plane_depth(self.camera, actual_pose, rotation)
        result = self.observe(evidence, depth, pose=reported, rotation=rotation)
        self.assertTrue(result['accepted'])
        self.assertGreater(result['newGroundCells'], 40)
        wrong = ExplorationEvidence(self.world)
        self.observe(wrong, depth, pose=reported, rotation=self.camera.rotation(reported))
        self.assertFalse(wrong.ground_seen.any())
        np.testing.assert_array_equal(evidence.public()['cameraPose']['rotationWorldToCamera'], rotation)

    def test_four_neighbours_and_subcell_points_must_all_agree(self):
        world = flat_world(1)
        pose = Pose(.5, .5, 2., 0., -90.)
        rotation = self.camera.rotation(pose)
        clean = plane_depth(self.camera, pose, rotation)
        # One bad pixel at a quarter-cell support, away from the centre, must
        # prevent whole-native-cell credit despite the matching centre depth.
        fov, _, uv, _, _ = self.camera.project(np.array([[.25, .25, 0.]]), pose, rotation)
        self.assertTrue(fov[0])
        x, y = np.floor(uv[0]).astype(int)
        for value in (np.nan, 1., 10000.):
            depth = clean.copy()
            depth[y+1, x+1] = value
            evidence = ExplorationEvidence(world)
            result = self.observe(evidence, depth, pose=pose, rotation=rotation)
            self.assertTrue(result['accepted'])
            self.assertFalse(evidence.ground_seen.any())

    def test_cumulative_green_and_latest_occlusion_remain_independent(self):
        evidence = ExplorationEvidence(self.world)
        self.observe(evidence, plane_depth(self.camera, self.pose, self.rotation))
        self.observe(evidence, np.full((80, 80), 5.), stamp=2)
        self.assertTrue(evidence.ground_seen.all())
        self.assertTrue(evidence.current_blocked.all())
        self.assertEqual(set(evidence.states()), {2})
        self.assertEqual(len(evidence.public()['blockedCells']), 64)
        self.assertEqual(evidence.metrics()['coveredArea'], 64.)

    def test_supported_depth_with_poor_gsd_is_separate_from_coverage_and_unknown(self):
        self.camera.max_gsd = .1
        evidence = ExplorationEvidence(self.world)
        result = self.observe(evidence, plane_depth(self.camera, self.pose, self.rotation))
        self.assertTrue(result['accepted'])
        self.assertEqual(result['newGroundArea'], 0.)
        self.assertEqual(result['qualityLimitedCells'], 64)
        self.assertEqual(result['qualityDiagnostics']['gsdLimitedCells'], 64)
        self.assertEqual(result['qualityDiagnostics']['incidenceLimitedCells'], 0)
        self.assertFalse(evidence.current_unknown.any())
        self.assertFalse(evidence.current_blocked.any())
        self.assertEqual(evidence.public()['qualityLimitedCells'], list(range(64)))
        self.assertEqual(evidence.metrics()['qualityLimitedArea'], 64.)
        self.assertEqual(evidence.metrics()['coverage'], 0.)
        self.assertEqual(evidence.public()['qualityThresholds']['maxGsdMetersPerPixel'], .1)
        # Better optical sampling in a later frame may establish real coverage.
        self.camera.max_gsd = .6
        self.observe(evidence, plane_depth(self.camera, self.pose, self.rotation), stamp=2)
        self.assertTrue(evidence.ground_seen.all())
        self.assertFalse(evidence.current_quality_limited.any())

    def test_grazing_quality_reason_is_distinct_and_unknown_ground_is_excluded(self):
        self.camera.min_incidence = 1.
        self.camera.max_gsd = 100.
        self.world.known[0, 0] = False
        evidence = ExplorationEvidence(self.world)
        result = self.observe(evidence, plane_depth(self.camera, self.pose, self.rotation))
        self.assertEqual(result['qualityLimitedCells'], 63)
        self.assertEqual(result['qualityDiagnostics']['gsdLimitedCells'], 0)
        self.assertEqual(result['qualityDiagnostics']['incidenceLimitedCells'], 63)
        self.assertNotIn(0, evidence.public()['qualityLimitedCells'])
        self.assertIn(0, evidence.public()['unknownCells'])

    def test_occlusion_invalid_depth_and_partial_subcell_support_are_not_poor_quality(self):
        self.camera.max_gsd = .1
        evidence = ExplorationEvidence(self.world)
        self.observe(evidence, np.full((80, 80), 5.))
        self.assertTrue(evidence.current_blocked.all())
        self.assertFalse(evidence.current_quality_limited.any())
        depth = np.full((80, 80), np.nan)
        depth[0, 0] = 10.
        self.observe(evidence, depth, stamp=2)
        self.assertFalse(evidence.current_blocked.any())
        self.assertFalse(evidence.current_quality_limited.any())
        self.assertTrue(evidence.current_unknown.all())
        small = flat_world(1)
        pose = Pose(.5, .5, 2., 0., -90.)
        rotation = self.camera.rotation(pose)
        depth = plane_depth(self.camera, pose, rotation)
        self.camera.max_gsd = .01
        _, _, uv, _, _ = self.camera.project(np.array([[.25, .25, 0.]]), pose, rotation)
        x, y = np.floor(uv[0]).astype(int)
        depth[y+1, x+1] = np.nan
        evidence = ExplorationEvidence(small)
        self.observe(evidence, depth, pose=pose, rotation=rotation)
        self.assertFalse(evidence.ground_seen.any())
        self.assertFalse(evidence.current_quality_limited.any())

    def test_quality_overlay_preserves_historical_green_and_is_latest_frame_only(self):
        evidence = ExplorationEvidence(self.world)
        clean = plane_depth(self.camera, self.pose, self.rotation)
        self.observe(evidence, clean)
        self.camera.max_gsd = .1
        result = self.observe(evidence, clean, stamp=2)
        self.assertEqual(result['qualityDiagnostics']['previouslySeenQualityLimitedCells'], 64)
        self.assertEqual(set(evidence.states()), {2})
        self.assertEqual(evidence.metrics()['coveredArea'], 64.)
        self.assertEqual(evidence.metrics()['unconfirmedQualityLimitedArea'], 0.)
        self.assertEqual(len(evidence.public()['qualityLimitedCells']), 64)
        # Looking away clears this frame's quality overlay, not historical green.
        pose = Pose(100., 100., 10., 0., -90.)
        rotation = self.camera.rotation(pose)
        self.observe(evidence, plane_depth(self.camera, pose, rotation), stamp=3, pose=pose, rotation=rotation)
        self.assertFalse(evidence.current_quality_limited.any())
        self.assertTrue(evidence.ground_seen.all())
        self.assertEqual(evidence.metrics()['outOfViewArea'], 64.)

    def test_invalid_frames_and_geometry_add_no_evidence(self):
        for change in ('shape', 'nan', 'zero', 'range', 'rotation', 'intrinsic', 'pose'):
            evidence = ExplorationEvidence(self.world)
            camera = Camera(80, 80)
            rotation = self.rotation.copy()
            pose = self.pose
            depth = np.full((80, 80), 10.)
            if change == 'shape': depth = np.ones((20, 20))
            if change == 'nan': depth[:] = np.nan
            if change == 'zero': depth[:] = 0.
            if change == 'range': depth[:] = 10000.
            if change == 'rotation': rotation[0, 0] = np.nan
            if change == 'intrinsic': camera.K[0, 0] = 0.
            if change == 'pose': pose = Pose(float('nan'), 4., 10.)
            before = evidence.public()
            result = evidence.observe(camera, pose, rotation, depth, 1, 1., self.pose)
            self.assertFalse(result['accepted'], change)
            self.assertEqual(before, evidence.public(), change)

    def test_obstacle_hits_are_actual_axial_reconstruction_and_do_not_edit_world(self):
        evidence = ExplorationEvidence(self.world)
        original = self.world.surface.copy()
        result = self.observe(evidence, plane_depth(self.camera, self.pose, self.rotation, 3.))
        self.assertGreater(len(result['obstacleHits']), 0)
        self.assertLessEqual(len(result['obstacleHits']), evidence.max_obstacle_hits)
        self.assertTrue(all(abs(hit['z']-3.) < 1e-9 for hit in result['obstacleHits']))
        np.testing.assert_array_equal(self.world.surface, original)
        self.assertNotIn('states', evidence.public(full=False))
        json.dumps(result, allow_nan=False)


if __name__ == '__main__':
    unittest.main()

import unittest

import numpy as np

from .m1.camera_fov import Camera, Pose
from .m1.visibility_engine import line_of_sight
from .native_route_audit import audit_native_route
from .prediction import _ray_world
from .world import World


class NativeRouteAuditTests(unittest.TestCase):
    def setUp(self):
        base = np.zeros((9, 9))
        self.world = World([0., 0., 4.5, 4.5], .5, base.copy(), base.copy(), np.ones_like(base, bool))
        self.pose = Pose(.25, 2.25, 3., 90., -50.)

    def audit(self, poses, fov=70., max_range=12., **options):
        cell = self.world.resolution**2
        result = dict(world=dict(name=self.world.name, width=9, height=9, resolution=.5,
                      bounds=self.world.bounds, rowOrder='south-to-north'), options=dict(hfov=fov, maxRange=max_range, **options),
                      targetArea=cell*self.world.target.sum(), knownTargetArea=cell*(self.world.target & self.world.known).sum())
        route = dict(frames=[dict(pose=p.public()) for p in poses], coveredArea=2.)
        return audit_native_route(self.world, result, {'route': route})

    def test_native_union_matches_full_unfiltered_oracle_with_wall_unknown_and_repeated_poses(self):
        w = self.world
        w.surface[:, 3] = 4.
        w.target[0, 0] = False
        w.known[3, 2] = False
        poses = [self.pose, self.pose, Pose(1.25, .75, 2., 0., -55.)]
        camera = Camera(hfov=70., max_range=12.)
        expected = np.zeros(w.target.size, bool)
        for pose in poses:
            fov, _, _, _, _ = camera.project(w.points, pose)
            distance = np.linalg.norm(w.points-pose.position, axis=1)
            visible, _ = line_of_sight(_ray_world(w, reviewed_ground=True), pose.position, w.points)
            expected |= w.target.ravel() & w.known.ravel() & (distance <= 12.) & fov & visible
        self.assertGreater(expected.sum(), 0)
        self.assertFalse(expected.reshape(w.h, w.w)[:, 3:].any())
        audit = self.audit(poses)
        self.assertEqual(audit['nativePredictedArea'], expected.sum()*.25)
        self.assertEqual(audit['nativeUncoveredArea'], audit['targetArea']-audit['nativePredictedArea'])
        self.assertEqual(audit['distinctPoseCount'], 2)
        self.assertEqual(audit['unknownTargetArea'], .25)
        self.assertEqual(audit['actualObservedArea'], 0.)
        self.assertEqual(audit['sampledMinusNativeArea'], 2.-expected.sum()*.25)

    def test_reviewed_endpoint_supported_but_distance_and_fov_still_apply(self):
        w = self.world
        w.target[:] = False
        w.target[4, 4] = True
        w.surface[4, 4] = .15
        pose = Pose(2.25, 2.25, 3., 0., -90.)
        self.assertEqual(self.audit([pose])['nativePredictedArea'], 0.)
        self.assertEqual(self.audit([pose], cameraOcclusion=False)['nativePredictedArea'], .25)
        self.assertEqual(self.audit([pose], max_range=2.99, cameraOcclusion=False)['nativePredictedArea'], 0.)
        w.reviewed_optical_upper = np.full(w.surface.shape, np.nan)
        w.reviewed_optical_upper[4, 4] = .2
        supported = self.audit([pose])
        self.assertEqual(supported['nativePredictedArea'], .25)
        self.assertEqual(supported['largestNativeUncoveredArea'], 0.)
        self.assertEqual(self.audit([pose], max_range=2.99)['nativePredictedArea'], 0.)
        self.assertEqual(self.audit([Pose(2.25, 2.25, 3., 0., 0.)])['nativePredictedArea'], 0.)

    def test_empty_route_preserves_full_candidate_denominator(self):
        r = self.audit([])
        self.assertEqual(r['nativePredictedArea'], 0.)
        self.assertEqual(r['largestNativeUncoveredArea'], 20.25)

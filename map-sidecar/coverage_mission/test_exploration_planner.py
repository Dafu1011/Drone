import unittest
import numpy as np

from .exploration_planner import LiveRouteBuilder
from .m1.camera_fov import Camera, Pose
from .world import demo_world


class LiveRoutePlannerTests(unittest.TestCase):
    def test_real_camera_speed_native_remaining_and_cache(self):
        world = demo_world('single', 2)
        camera = Camera(320, 240, hfov=60, max_range=80)
        home = Pose(20, 20, 20, 0, -45)
        builder = LiveRouteBuilder()
        seen = np.zeros(world.target.size, bool)
        first = builder(world=world, current=home, camera=camera, seen=seen,
                        budget_remaining=70, home=home, navigation=world,
                        options=dict(speed=2, maxAltitude=60))
        self.assertAlmostEqual(first['planning']['hfov'], 60)
        self.assertEqual(first['planning']['cameraWidth'], 320)
        self.assertTrue(first['planning']['rebuiltGeometry'])
        self.assertLessEqual(first['route']['duration']+first['planning']['returnReserve'], 70)
        cell = int(np.flatnonzero(world.target)[0])
        seen[cell] = True
        second = builder(world=world, current=home, camera=camera, seen=seen,
                         budget_remaining=70, home=home, navigation=world,
                         options=dict(speed=2, maxAltitude=60))
        self.assertFalse(second['planning']['rebuiltGeometry'])
        self.assertEqual(first['route']['remainingGroundArea']-second['route']['remainingGroundArea'], 4.)
        self.assertEqual(second['route']['actualObservedArea'], 4.)
        self.assertTrue(all(p['z'] == 20 for p in second['route']['points']))

    def test_native_evidence_and_controller_speed_must_match(self):
        world = demo_world('single', 2)
        builder = LiveRouteBuilder()
        args = dict(world=world, current=Pose(20, 20, 20), camera=Camera(),
                    seen=np.zeros(world.target.size, bool), budget_remaining=60,
                    home=Pose(20, 20, 20), navigation=world)
        with self.assertRaises(ValueError):
            builder(**dict(args, seen=np.zeros(3, bool)))
        with self.assertRaises(ValueError):
            builder(**args, options=dict(speed=5))


if __name__ == '__main__':
    unittest.main()

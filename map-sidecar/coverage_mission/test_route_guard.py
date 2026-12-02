import unittest
import numpy as np
from .route_guard import corridor_obstacles,add_obstacles
from .m1.camera_fov import Pose,Camera
from .world import World
from .planner import Planner,Config


class RouteGuardTests(unittest.TestCase):
    def test_real_wall_blocks_a_map_clear_segment(self):
        camera=Camera(80,60);pose=Pose(20,20,20,0,0)
        points=corridor_obstacles(camera,pose,camera.rotation(pose),np.full((60,80),6.),
                                 pose.position,[20,24,20],3.)
        self.assertGreater(len(points),0)
        self.assertTrue(np.allclose(points[:,1],26))

    def test_distant_wall_and_ground_do_not_block_corridor(self):
        camera=Camera(80,60);pose=Pose(20,20,20,0,0)
        points=corridor_obstacles(camera,pose,camera.rotation(pose),np.full((60,80),30.),
                                 pose.position,[20,24,20],3.)
        self.assertEqual(len(points),0)
        down=Pose(20,20,20,0,-90)
        self.assertEqual(len(corridor_obstacles(camera,down,camera.rotation(down),np.full((60,80),20.),
                            pose.position,[20,24,20],3.)),0)

    def test_departure_away_from_obstacle_is_allowed(self):
        camera=Camera(80,60);pose=Pose(20,20,20,0,0)
        points=corridor_obstacles(camera,pose,camera.rotation(pose),np.full((60,80),2.),
                                 pose.position,[20,16,20],3.)
        self.assertEqual(len(points),0)

    def test_settling_and_aircraft_body_pixels_do_not_poison_navigation(self):
        camera=Camera(80,60);pose=Pose(20,20,20,0,0)
        for distance,end in ((2.,[20,20.2,20]),(.4,[20,24,20])):
            self.assertEqual(len(corridor_obstacles(camera,pose,camera.rotation(pose),
                np.full((60,80),distance),pose.position,end,3.)),0)

    def test_depth_changes_navigation_only_and_invalidates_cached_routes(self):
        z=np.zeros((50,50));w=World([0,0,50,50],1,z,z.copy(),np.ones_like(z,bool))
        p=Planner(w,Camera(),Config(),Pose(20,20,20))
        self.assertTrue(p.path([20,20,20],[20,28,20]));self.assertTrue(p.route_cache)
        cells=add_obstacles(p,np.array([[20.5,25.5,20.],[20.5,25.5,15.]]))
        self.assertEqual(cells,1);self.assertFalse(p.route_cache)
        self.assertEqual(p.navigation.surface[25,20],20.5)
        self.assertEqual(w.surface[25,20],0.)
        self.assertFalse(p.safe_segment([20,20,20],[20,28,20]))


if __name__=='__main__':unittest.main()

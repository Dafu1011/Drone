import unittest
from types import SimpleNamespace as NS
from unittest.mock import patch,Mock
import numpy as np
from .world import World,demo_world
from .planner import Planner,Config
from .m1.camera_fov import Camera,Pose
from .search_targets import configure_navigation,IdealSyntheticDetector
from .search import SearchMission,SearchPolicy


class NavigationTests(unittest.TestCase):
    def mission(self,world,home=Pose(12.5,50.5,20)):
        planner=Planner(world,Camera(),Config(budget=300,speed=2),home)
        mission=NS(world=world,planner=planner);configure_navigation(mission);return mission

    def test_semantic_unknown_is_not_height_unknown_and_never_credits_coverage(self):
        w=demo_world('single');w.calibration_labels=np.ones(w.surface.shape,np.uint8)
        w.calibration_labels[:,20:35]=0;w.known[:,20:35]=False
        original=(w.target.copy(),w.known.copy(),w.calibration_labels.copy());p=self.mission(w).planner
        self.assertTrue(p.safe_segment([12,50,20],[38,50,20],1.))
        for before,after in zip(original,(w.target,w.known,w.calibration_labels)):np.testing.assert_array_equal(before,after)
        # A real missing height or a measured obstacle still rejects the same route.
        w.surface[:,26]=np.nan;p=self.mission(w).planner
        self.assertFalse(p.safe_segment([12,50,20],[38,50,20],1.))
        w.surface[:,26]=19.;p=self.mission(w).planner
        self.assertFalse(p.safe_segment([12,50,20],[38,50,20],1.))

    def test_known_low_structure_can_be_overflown_without_becoming_scanned_ground(self):
        w=demo_world('single');w.calibration_labels=np.where(w.target,1,2).astype(np.uint8)
        p=self.mission(w).planner
        self.assertFalse(p.safe_segment([12,50,20],[106,50,20]))
        self.assertTrue(p.safe_segment([12,50,35],[106,50,35],1.))
        self.assertFalse(w.target[50,60])

    def test_ground_calibration_does_not_certify_roof_collision_height(self):
        w=demo_world('single');w.surface[:]=0.;w.surface[34:66,48:72]=16.
        w.calibration_labels=np.where(w.surface>2,2,1).astype(np.uint8)
        p=self.mission(w).planner
        self.assertFalse(p.safe_segment([12,50,20],[106,50,20]))
        self.assertTrue(p.safe_segment([12,50,30],[106,50,30]))
        self.assertEqual(w.surface[50,60],16.)
        self.assertEqual(p.navigation.surface[50,60],22.)

    def test_astar_tries_other_grid_connectors_when_nearest_is_blocked(self):
        z=np.zeros((30,30));z[:19,17]=40.;z[10,8]=40.
        w=World([0,0,30,30],1,z,np.zeros_like(z),np.ones_like(z,bool))
        p=Planner(w,Camera(),Config(clearance=1),Pose(11.1,10.5,20));p.navigation=w
        start=p.home.position;end=np.array([24.5,10.5,20.])
        self.assertTrue(p.safe_segment(start,start,1.))
        self.assertFalse(p.safe_segment(start,[10.5,10.5,20],1.))
        path=p.path(start,end)
        self.assertIsNotNone(path)
        self.assertTrue(all(p.safe_segment(a,b,1.) for a,b in zip(path,path[1:])))

    def corridor(self):
        surface=np.full((100,120),50.);surface[44:57,:]=0
        w=World([0,0,120,100],1,surface,np.zeros_like(surface),surface==0)
        w.calibration_labels=np.where(w.target,1,2).astype(np.uint8)
        return self.mission(w)

    def test_return_routes_at_current_height_before_descending(self):
        z=np.zeros((40,40));z[8:14,8:14]=20.;z[5:28,20:23]=40.
        w=World([0,0,40,40],1,z,np.zeros_like(z),np.ones_like(z,bool))
        p=Planner(w,Camera(),Config(clearance=1),Pose(32.5,10.5,15));p.navigation=w
        start=np.array([10.5,10.5,24.]);end=p.home.position
        self.assertFalse(p.safe_segment(start,[start[0],start[1],end[2]],1.))
        self.assertFalse(p.safe_segment(start,[end[0],end[1],start[2]],1.))
        path=p.path(start,end)
        self.assertIsNotNone(path)
        self.assertTrue(all(p.safe_segment(a,b,1.) for a,b in zip(path,path[1:])))
        np.testing.assert_allclose(path[-1],end)

    def test_route_can_climb_over_barrier_and_descend(self):
        z=np.zeros((30,30));z[:,14:17]=22.
        w=World([0,0,30,30],1,z,np.zeros_like(z),np.ones_like(z,bool))
        p=Planner(w,Camera(),Config(clearance=1),Pose(24.5,15.5,20));p.navigation=w
        path=p.path([5.5,15.5,20],p.home.position)
        self.assertIsNotNone(path);self.assertGreater(max(v[2] for v in path),23.)
        self.assertTrue(all(p.safe_segment(a,b,1.) for a,b in zip(path,path[1:])))
        p.cfg.max_altitude=21;p.route_cache.clear()
        self.assertIsNone(p.path([5.5,15.5,20],p.home.position))

    def test_local_candidates_find_a_corridor_between_global_sampling_rows(self):
        m=self.corridor();p=m.planner;coverage=NS(seen=np.zeros(m.world.target.size,bool))
        candidates=p.candidates(coverage,p.home)
        self.assertTrue(any(abs(pose.x-p.home.x)>=6 and abs(pose.y-p.home.y)<1 for pose in candidates))
        self.assertTrue(all(p.safe_segment(pose.position,pose.position,1.) for pose in candidates))

    def test_facade_exploration_moves_even_without_predicted_new_ground(self):
        m=self.corridor();p=m.planner;p.explore_no_gain=True;seen=np.zeros(m.world.target.size,bool)
        with patch.object(p,'visibility',return_value=seen.copy()):option=p.choose(NS(seen=seen),p.home,35)
        self.assertIsNotNone(option);self.assertEqual(option['kind'],'exploration_view')
        self.assertEqual(option['gain'],0);self.assertGreaterEqual(np.linalg.norm(option['pose'].position[:2]-p.home.position[:2]),6)
        self.assertFalse(seen.any());self.assertTrue(p.path(option['pose'].position,p.home.position))

    def test_no_free_space_has_specific_stop_diagnostics(self):
        m=self.corridor();m.planner.navigation.surface[:]=100
        m.planner.navigation._inflated.clear()
        result=m.planner.choose(NS(seen=np.zeros(m.world.target.size,bool)),m.planner.home,35)
        self.assertIsNone(result);self.assertEqual(m.planner.last_diagnostics['stopReason'],'no_navigable_viewpoint')

    def test_after_panorama_prefer_translation_over_repeated_in_place_views(self):
        m=self.corridor();p=m.planner;p.explore_no_gain=True;seen=np.zeros(m.world.target.size,bool)
        with patch.object(p,'visibility',return_value=np.ones_like(seen)):option=p.choose(NS(seen=seen),p.home,35)
        self.assertGreaterEqual(np.linalg.norm(option['pose'].position[:2]-p.home.position[:2]),6)

    def test_planning_timeout_retries_before_returning(self):
        w=demo_world('single',2);adapter=Mock(control=True)
        m=SearchMission(w,Config(budget=300),adapter=adapter,detector=IdealSyntheticDetector(w),task=dict(id='fixture'),policy=SearchPolicy(scope='ground'))
        m.status='running';m.elapsed=35
        m.planner.last_diagnostics=dict(stopReason='planning_time_slice_exhausted')
        with patch.object(m.planner,'choose',return_value=None),patch.object(m,'_clock'),patch.object(m,'start_return') as return_home:
            m.tick();m.tick();return_home.assert_not_called();self.assertEqual(m.planning_retries,2)
            m.tick();return_home.assert_called_once_with('planning_time_slice_exhausted')

    def test_planning_time_rejects_expired_choice_but_keeps_feasible_alternative(self):
        w=demo_world('single');home=Pose(12,50,20,90,-40);p=Planner(w,Camera(),Config(budget=60,speed=1,reserve=20),home)
        p.return_factor=2.;far=Pose(21,50,20,90,-40);near=Pose(18,50,20,90,-40);clock=[0.]
        def visibility(pose):
            clock[0]+=2.;mask=np.zeros(w.target.size,bool);mask[:100 if pose==far else 10]=True;return mask
        with patch('coverage_mission.planner.time.perf_counter',side_effect=lambda:clock[0]),\
             patch.object(p,'candidates',return_value=[far,near]),patch.object(p,'path',side_effect=lambda a,b,deadline=None:[a.tolist(),b.tolist()]),\
             patch.object(p,'visibility',side_effect=visibility):
            option=p.choose(NS(seen=np.zeros(w.target.size,bool)),home,10)
        self.assertEqual(option['pose'],near)
        self.assertGreater(p.last_diagnostics['budgetRejected'],0)


if __name__=='__main__':unittest.main()

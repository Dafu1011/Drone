import json
import unittest
from unittest.mock import patch

import numpy as np

from .blind_planner import BlindPlanner
from .m1.camera_fov import Camera, Pose
from .planner import Config
from .region_scheduler import RegionScheduler
from .surface_coverage import SurfaceCoverage
from .world import World


class RegionalSearchTests(unittest.TestCase):
    def make(self):
        z=np.zeros((100,160))
        world=World([0,0,160,100],1,z,z.copy(),np.ones_like(z,bool))
        surfaces=SurfaceCoverage(world)
        planner=BlindPlanner(world,Camera(),Config(budget=600),Pose(20,50,20),surfaces)
        return world,surfaces,planner

    def test_explicit_search_heights_survive_candidate_shortlist(self):
        _,_,planner=self.make()
        planner.search_altitudes=[14.,20.]
        planner.search_profile='facade'
        proposals,_=planner.proposals(planner.home,[(np.array([80.,50.,20.]),500.,'unseen_patch')])
        heights={round(entry[1].z,1) for entry in proposals}
        self.assertIn(14.,heights)
        self.assertIn(20.,heights)
        self.assertNotIn(44.,heights)
        self.assertTrue(all(planner.safe_segment(e[1].position,e[1].position) for e in proposals))

    def test_far_small_focus_is_not_removed_by_near_large_focus(self):
        _,_,planner=self.make()
        planner.search_altitudes=[14.,20.]
        focuses=[(np.array([35.,50.,20.]),10000.,'occluded_patch'),
                 (np.array([135.,50.,20.]),100.,'unseen_patch')]
        candidates,_=planner.proposals(planner.home,focuses)
        keys={tuple(planner._proposal_meta[planner.view_key(e[1])]['focus']) for e in candidates}
        self.assertIn(tuple(focuses[0][0]),keys)
        self.assertIn(tuple(focuses[1][0]),keys)

    def test_waiting_region_overtakes_repeated_low_gain_region(self):
        scheduler=RegionScheduler()
        nearby=(0,0);waiting=(2,1)
        for t in (0.,60.,120.):
            scheduler.begin(nearby,t)
            scheduler.complete(nearby,1.,1000.,t+30.)
        self.assertGreater(scheduler.priority(waiting,100.,160.),
                           scheduler.priority(nearby,10000.,160.))
        self.assertGreater(scheduler.urgency(nearby,400.),scheduler.urgency(nearby,160.))

    def test_persistent_blind_debt_survives_turn_but_only_confirmation_clears_it(self):
        _,surfaces,_=self.make()
        n=surfaces.model.n;confirmed=np.zeros(n,bool);blocked=confirmed.copy();blocked[0]=True
        cam=Camera(4,4);pose=Pose(20,50,20);depth=np.full((4,4),np.nan)
        with patch.object(surfaces.model,'confirm',return_value=(confirmed,blocked,confirmed)):
            surfaces.observe(cam,pose,cam.rotation(pose),depth,1.,pose)
        with patch.object(surfaces.model,'confirm',return_value=(confirmed,confirmed,confirmed)):
            surfaces.observe(cam,pose,cam.rotation(pose),depth,2.,pose)
        self.assertFalse(surfaces.face_occluded.any())
        self.assertTrue(surfaces.face_blind[0])
        self.assertGreater(surfaces.planning_weights()[1].sum(),0.)
        self.assertFalse(surfaces.face_seen[0])
        seen=confirmed.copy();seen[0]=True
        with patch.object(surfaces.model,'confirm',return_value=(seen,confirmed,confirmed)):
            surfaces.observe(cam,pose,cam.rotation(pose),depth,3.,pose)
        self.assertTrue(surfaces.face_seen[0])
        self.assertFalse(surfaces.face_blind[0])

    def test_raw_voxel_counts_do_not_hide_near_zero_reference_gain(self):
        _,surfaces,planner=self.make()
        choice=dict(pose=Pose(60,50,20),gain=1000.,referenceGain=1000.)
        planner.begin_view(choice,0.)
        surfaces.last_observation=dict(newReferenceArea=.25,newSurfaceVoxels=20000)
        planner.observed(choice['pose'],20000)
        planner.complete_view(30.)
        feedback=planner.view_feedback[-1]
        self.assertEqual(feedback['actualReferenceArea'],.25)
        self.assertEqual(feedback['newSurfaceVoxels'],20000)
        self.assertEqual(planner.regions.state(feedback['region'])['lowGainStreak'],1)
        json.dumps(feedback)

    def test_interrupted_view_is_not_labelled_failed(self):
        _,surfaces,planner=self.make()
        choice=dict(pose=Pose(60,50,20),gain=1000.,referenceGain=1000.)
        planner.begin_view(choice,0.)
        surfaces.last_observation=dict(newReferenceArea=0.,newSurfaceVoxels=0)
        planner.observed(choice['pose'],0)
        planner.complete_view(1.,completed=False)
        self.assertEqual(planner.regions.state(planner.region_key(choice['pose'].position))['lowGainStreak'],0)

    def test_route_cost_counts_measured_per_frame_processing(self):
        _,_,planner=self.make();target=Pose(60,50,20,planner.home.yaw,planner.home.pitch)
        path=[planner.home.position,target.position]
        baseline=planner.search_duration(path,planner.home,target)
        planner.observation_seconds=3.
        samples=1+int(np.ceil(planner.travel_time(path)/planner.cfg.sample_seconds))
        self.assertAlmostEqual(planner.search_duration(path,planner.home,target)-baseline,3.*samples)

    def test_distant_focus_does_not_count_as_a_vehicle_region_visit(self):
        _,_,planner=self.make();pose=Pose(30,50,20)
        planner._proposal_meta[planner.view_key(pose)]=dict(region=(2,1))
        planner.begin_view(dict(pose=pose,gain=1000.,referenceGain=1000.),0.)
        self.assertEqual(planner.regions.state((2,1))['attempts'],0)
        self.assertEqual(planner.regions.state(planner.region_key(pose.position))['attempts'],1)

    def test_obstacle_clearance_can_add_a_safe_height_without_fixed_high_flight(self):
        world,_,planner=self.make();z=world.surface.copy();z[:,70:91]=22.
        planner.navigation=World(list(world.bounds),1,z,world.ground.copy(),world.target.copy())
        planner.search_altitudes=[14.,20.];planner.search_profile='facade'
        proposals,_=planner.proposals(planner.home,[(np.array([80.,50.,20.]),1000.,'unseen_patch')])
        self.assertTrue(any(p.z>=25.5 and planner.navigation.sample([p.position[:2]],4)[0]>=22
                            for _,p,_,_ in proposals))
        self.assertTrue(any(p.z==20. for _,p,_,_ in proposals))
        self.assertTrue(all(planner.safe_segment(p.position,p.position,1.) for _,p,_,_ in proposals))


if __name__=='__main__':
    unittest.main()

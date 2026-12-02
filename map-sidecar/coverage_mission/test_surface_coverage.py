import unittest
from unittest.mock import patch
import numpy as np
from .world import demo_world,World
from .surface_coverage import SurfaceCoverage,depth_points
from .m1.camera_fov import Camera,Pose
from .blind_planner import BlindPlanner
from .planner import Config
from .scene_calibration import fit_patches


class SurfaceTests(unittest.TestCase):
    def test_real_depth_covers_surfaces_independent_of_ground_mask_or_height_bias(self):
        w=demo_world('single');w.surface[:]=1.;w.ground[:]=1.;w.target[:]=False;w.known[:]=False
        s=SurfaceCoverage(w);camera=Camera(80,60);pose=Pose(60,50,20,0,-90)
        count=s.observe(camera,pose,camera.rotation(pose),np.full((60,80),20.),1,pose)
        self.assertGreater(count,500);self.assertEqual(s.public()['metrics']['targetArea'],12000)
        # Actual points are retained at the measured height. A biased prior
        # must NOT be silently declared observed just because XY coincides.
        self.assertGreater(len(s.voxels),500);self.assertEqual(s.public()['metrics']['coveredArea'],0)
        self.assertFalse(s.face_seen.any());self.assertFalse(w.target.any())
        self.assertEqual(s.public()['metrics']['coverageDomain'],'observed_3d_surfaces')

    def test_wall_samples_do_not_paint_hidden_ground_or_whole_roof(self):
        w=demo_world('single');s=SurfaceCoverage(w);camera=Camera(80,60);pose=Pose(60,20,20,0,0)
        s.observe(camera,pose,camera.rotation(pose),np.full((60,80),14.),1,pose)
        m=s.model
        self.assertGreater(s.face_seen[m.kind==3].sum(),100)
        self.assertFalse(s.face_seen[m.kind==0].any());self.assertFalse(s.face_seen[m.kind==4].any())
        self.assertFalse(s.face_seen[m.kind==5].any());self.assertFalse(s.coverage.seen.any())
        self.assertIn(5,s.states());self.assertGreater(len(s.voxels),s.face_seen.sum())

    def test_invalid_depth_cannot_add_green_and_historical_green_survives_occlusion(self):
        w=demo_world('single');s=SurfaceCoverage(w);camera=Camera(80,60);pose=Pose(12,50,20,0,-90)
        for invalid in (np.nan,0.,10000.):
            self.assertEqual(s.observe(camera,pose,camera.rotation(pose),np.full((60,80),invalid),1,pose),0)
        s.observe(camera,pose,camera.rotation(pose),np.full((60,80),20.),2,pose)
        old=s.coverage.seen.copy();s.observe(camera,pose,camera.rotation(pose),np.full((60,80),np.nan),3,pose)
        np.testing.assert_array_equal(s.coverage.seen,old)
        self.assertEqual(sum(x==2 for x in s.coverage.states()),int(old.sum()))

    def test_calibration_requires_spatial_support_and_independent_holdout_agreement(self):
        w=demo_world('single');w.calibration_labels=np.ones_like(w.target,np.uint8);w.ground[:]=1.;w.surface[:]=1.
        points=w.points.copy();points[:,2]=.15
        offsets,support,rows,p95=fit_patches(w,points,points+np.array([0,0,.02]))
        self.assertTrue(support.all());self.assertAlmostEqual(float(np.median(offsets)),-.85);self.assertLess(p95,.03)
        _,bad,_,p95=fit_patches(w,points,points+np.array([0,0,1.]))
        self.assertFalse(bad.any());self.assertIsNone(p95)


class BlindPlannerTests(unittest.TestCase):
    def make(self):
        w=demo_world('single');w.surface[:]=0.;w.ground[:]=0.;s=SurfaceCoverage(w);p=BlindPlanner(w,Camera(),Config(budget=600),Pose(12,50,20),s)
        return w,s,p

    def test_large_occluded_patch_is_prioritized_and_proposals_include_far_views(self):
        w,s,p=self.make();points=s.model.points;s.face_occluded[(points[:,0]>60)&(points[:,0]<110)&(points[:,1]>20)&(points[:,1]<80)]=True
        rem,blocked,_=p.weights();patches=p.patches(rem,blocked)
        self.assertEqual(patches[0][2],'occluded_patch');self.assertGreater(patches[0][1],400)
        proposals,_=p.proposals(p.home,patches)
        self.assertTrue(any(np.linalg.norm(x[1].position[:2]-p.home.position[:2])>45 for x in proposals))
        self.assertGreater(len({round(x[1].z) for x in proposals}),1)

    def test_repeated_zero_gain_positions_and_unmatched_predictions_lose_reward(self):
        w,s,p=self.make();before=p.novelty(p.home)
        for _ in range(10):p.observed(p.home,0)
        self.assertLess(p.novelty(p.home),before/3)
        remaining,_,reliable=p.weights();np.testing.assert_array_equal(remaining,reliable)
        s.face_missing[:]=10;_,_,penalized=p.weights();self.assertLess(penalized.sum(),reliable.sum()/2)
        self.assertFalse(s.coverage.seen.any())

    def test_budget_rejected_top_views_do_not_hide_a_feasible_lower_ranked_view(self):
        w,s,p=self.make();p.cfg.budget=30;p.return_factor=2.
        far=[Pose(94,30+i,20,0,-60) for i in range(12)];near=Pose(24,50,20,0,-60)
        candidates=[(1.,pose,'unseen_patch',1000.) for pose in far+[near]]
        def visibility(world,camera,pose):
            mask=np.zeros(world.target.size,bool);mask[:2000 if pose.x>80 else 50]=True
            return {'visible':mask}
        with patch.object(p,'proposals',return_value=(candidates,len(candidates))),patch('coverage_mission.blind_planner.predict',side_effect=visibility):
            selected=p.choose(s.coverage,p.home,0.)
        self.assertIsNotNone(selected);self.assertEqual(selected['pose'],near)
        self.assertGreaterEqual(p.last_diagnostics['budgetRejected'],12)
        self.assertEqual(p.last_diagnostics['evaluated'],13)


if __name__=='__main__':unittest.main()

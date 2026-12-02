import json
from pathlib import Path
import tempfile
import unittest
import numpy as np
from .district import DistrictAtlas,classify_terrain,supported_ground_labels
from .world import World,demo_world
from .planner import Planner,Config
from .m1.camera_fov import Camera,Pose


class GroundCalibrationTests(unittest.TestCase):
    def test_raised_roof_is_not_ground_and_missing_cells_stay_unknown(self):
        z=np.zeros((120,120),np.float32);z[35:65,45:75]=20;z[:8,:8]=np.nan
        ground,labels=classify_terrain(z,np.isfinite(z).astype(float),1)
        self.assertEqual(labels[50,60],2);self.assertEqual(labels[90,90],1)
        self.assertTrue((labels[:8,:8]==0).all());self.assertAlmostEqual(ground[50,60],0)

    def test_slope_is_modelled_without_a_fixed_world_zero(self):
        yy,xx=np.indices((100,100));z=100+xx*.04+yy*.025
        ground,labels=classify_terrain(z,np.ones_like(z),1)
        self.assertEqual(labels[50,50],1);self.assertAlmostEqual(ground[50,50],z[50,50],places=2)

    def test_partial_depth_support_is_unknown(self):
        z=np.zeros((30,30));fraction=np.ones_like(z);fraction[15,15]=.6
        _,labels=classify_terrain(z,fraction,1);self.assertEqual(labels[15,15],0)

    def test_elevated_roof_candidates_keep_target_area_as_unknown(self):
        ground=np.array([[1.,8.,31.,1.]]);labels=np.array([[1,1,1,2]],np.uint8)
        result=supported_ground_labels(ground,labels,1.)
        self.assertEqual(result.tolist(),[[1,0,0,2]])
        self.assertEqual((result!=2).sum(),(labels!=2).sum())

    def test_aggregation_preserves_obstacle_max_and_fine_target_area(self):
        with tempfile.TemporaryDirectory() as d:
            root=Path(d);folder=root/'data/coverage-district01';folder.mkdir(parents=True)
            tile=dict(id='fixture',bounds=[0,0,4,4],coreBounds=[0,0,4,4])
            meta=dict(tiles=[tile],atlasVersion='test',fingerprint='scene',createdAt='test',sceneId='test',targetArea=12.,groundArea=11.75,unknownArea=.25)
            (folder/'manifest.json').write_text(json.dumps(meta));(root/'data/atlas-current.json').write_text(json.dumps(dict(version='test',fingerprint='scene')))
            z=np.zeros((8,8),np.float32);z[2:6,2:6]=30;labels=np.ones((8,8),np.uint8);labels[2:6,2:6]=2;labels[0,0]=0
            np.savez(folder/'fixture.npz',surface=z,ground=np.zeros_like(z),labels=labels,valid=np.ones_like(z))
            a=DistrictAtlas(root);w=a.world([0,0,4,4],2)
            self.assertEqual(w.surface.max(),30);self.assertEqual(w.target_area.sum(),12)
            self.assertEqual(a.query([[.25,3.75]])[2][0],0)
            self.assertTrue(np.isnan(a.query([[10,10]])[0][0]))


class LiveNavigationTests(unittest.TestCase):
    def test_unverified_low_roof_cannot_be_flown_over(self):
        coarse=demo_world('single',2);planner=Planner(coarse,Camera(),Config(),Pose(12,50,40))
        self.assertTrue(planner.safe_segment([12,50,40],[104,50,40]))
        nav=demo_world('single',1);nav.surface[~nav.target]=np.inf;planner.navigation=nav
        self.assertFalse(planner.safe_segment([12,50,40],[104,50,40]))
        path=planner.path([12,50,40],[104,50,40]);self.assertIsNotNone(path)
        self.assertTrue(all(planner.safe_segment(a,b) for a,b in zip(path,path[1:])))

    def test_view_deduplication_tolerates_pose_noise(self):
        planner=Planner(demo_world(),Camera(),Config(),Pose(12,50,35))
        self.assertEqual(planner.view_key(Pose(12,50,35,300,-85)),planner.view_key(Pose(12.01,50.01,35.002,300.01,-85.002)))

    def test_live_return_allows_small_altitude_tracking_error(self):
        world=demo_world('single',1);planner=Planner(world,Camera(),Config(),Pose(12,50,35));planner.navigation=world
        self.assertTrue(planner.safe_segment([12,50,60.036],[12,50,35]))
        self.assertFalse(planner.safe_segment([12,50,61],[12,50,35]))

    def test_return_keeps_safe_cruise_height_before_descending(self):
        world=demo_world('single',1);planner=Planner(world,Camera(),Config(),Pose(104,50,12));planner.navigation=world
        start=np.array([12.,50.,44.]);end=planner.home.position
        self.assertFalse(planner.safe_segment(start,end,1.))
        # An already expired A* deadline still permits the constant-size safe
        # connector checks; this return must not depend on a grid search.
        route=planner.path(start,end,deadline=0.)
        self.assertIsNotNone(route);self.assertEqual(len(route),3)
        self.assertEqual(route[1],[104.,50.,44.])
        self.assertTrue(all(planner.safe_segment(a,b,1.) for a,b in zip(route,route[1:])))


if __name__=='__main__':unittest.main()

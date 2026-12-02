import unittest
import numpy as np
from .district import BOUNDS
from .district_mission import DistrictMission
from .world import World
from .planner import Config
from .m1.camera_fov import Camera,Pose


class AtlasFixture:
    def __init__(self):
        self.meta=dict(unknownArea=0.,groundArea=0.,status='fixture')
        self.source=self.world()

    def world(self,bounds=None,resolution=10):
        if bounds is None and hasattr(self,'source'):return self.source
        b=np.asarray(BOUNDS if bounds is None else bounds,float)
        b[:2]=np.floor(b[:2]/resolution)*resolution;b[2:]=np.ceil(b[2:]/resolution)*resolution
        width,height=np.rint((b[2:]-b[:2])/resolution).astype(int)
        surface=np.zeros((height,width));w=World(b.tolist(),resolution,surface,surface.copy(),
            np.zeros_like(surface,bool),metadata=dict(source='atlas',region='District01'))
        w.calibration_labels=np.ones_like(surface,np.uint8)
        return w

    def local(self,position,size=360,resolution=1):
        x,y=position[:2]
        return self.world([x-40,y-40,x+40,y+40],resolution)


class DepthFixture:
    control=False
    motion_trace=[]
    def __init__(self):
        self.pose=Pose(-4500.,6000.,20.,0.,-90.);self.camera=Camera(80,60)
    def vehicle_pose(self):return self.pose
    def capture(self):
        return self.pose,self.camera,self.camera.rotation(self.pose),np.full((60,80),20.),1


class DistrictSurfaceTests(unittest.TestCase):
    def test_all_surfaces_use_fine_depth_evidence_without_mutating_atlas_mask(self):
        atlas=AtlasFixture();adapter=DepthFixture()
        mission=DistrictMission(atlas,Config(budget=600),home=adapter.pose,adapter=adapter)
        mission.observe();data=mission.public()
        self.assertFalse(atlas.source.target.any())
        self.assertGreater(data['surfaceCoverage']['surfaceVoxels'],1000)
        self.assertEqual(data['surfaceCoverage']['voxelResolution'],.5)
        self.assertEqual(data['metrics']['targetArea'],6720000.)
        self.assertEqual(data['metrics']['coverageDomain'],'observed_3d_surfaces')
        self.assertIsNone(data['metrics']['wholeSceneKnownFraction'])
        self.assertGreater(mission.surface_coverage.face_seen.sum(),0)
        self.assertEqual(mission.planner.last_diagnostics,{})
        self.assertGreater(len(mission.planner.visits),0)


if __name__=='__main__':unittest.main()

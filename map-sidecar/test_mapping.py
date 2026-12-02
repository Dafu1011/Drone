import unittest
import numpy as np
from mapping import project,rotation
class ProjectionTests(unittest.TestCase):
    def test_forward_depth_to_enu(self):
        out=project(np.array([[10.]]),np.array([[[100,120,140]]]),[100,200,-30],[0,0,0,1],90,stride=1)
        self.assertEqual(out,[[200.,110.,30.,100.,120.,140.]])
    def test_down_camera(self):
        q=[0,-2**-.5,0,2**-.5]
        out=project(np.array([[10.]]),np.array([[[1,2,3]]]),[100,200,-30],q,90,stride=1)
        self.assertEqual(out[0][:3],[200.,100.,20.])
    def test_invalid_and_far_depth_filtered(self):
        dep=np.array([[np.nan,0,-1,10000,10]])
        out=project(dep,np.zeros((1,5,3)),[0,0,0],[0,0,0,1],90,stride=1)
        self.assertEqual(len(out),1)
    def test_behind_surface_never_filled(self):
        out=project(np.array([[5.]]),np.zeros((1,1,3)),[0,0,0],[0,0,0,1],90,stride=1)
        self.assertEqual(len(out),1)
        self.assertEqual(out[0][:3],[0.,5.,0.])
if __name__=='__main__':unittest.main()

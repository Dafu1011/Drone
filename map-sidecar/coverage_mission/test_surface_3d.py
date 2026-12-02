import unittest
import numpy as np
from .world import demo_world,World
from .surface_coverage import SurfaceCoverage
from .blind_planner import BlindPlanner
from .m1.camera_fov import Camera,Pose
from .planner import Config


def box_depth(world,camera,pose):
    """Independent analytic first-hit renderer (ground plane + solid boxes)."""
    yy,xx=np.indices((camera.height,camera.width))
    rays=(camera.rotation(pose).T@np.linalg.solve(camera.K,np.stack([xx.ravel(),yy.ravel(),np.ones(xx.size)]))).T
    with np.errstate(divide='ignore',invalid='ignore'):
        result=-pose.z/rays[:,2]
    result=np.where((rays[:,2]<-1e-9)&(result>.1),result,np.inf)
    for box in world.buildings:
        x,y,X,Y=box['bounds'];lo=np.array([x,y,0]);hi=np.array([X,Y,box['height']])
        with np.errstate(divide='ignore',invalid='ignore'):
            a=(lo-pose.position)/rays;b=(hi-pose.position)/rays
        near=np.minimum(a,b).max(axis=1);far=np.maximum(a,b).min(axis=1)
        hit=(far>=near)&(near>.1)
        result[hit]=np.minimum(result[hit],near[hit])
    return np.where(result<=camera.max_range,result,np.nan).reshape(camera.height,camera.width)


class HeightAndFacadeTests(unittest.TestCase):
    def setUp(self):
        self.w=demo_world('single');self.s=SurfaceCoverage(self.w);self.c=Camera(160,120)

    def observe(self,p,t=1):
        return self.s.observe(self.c,p,self.c.rotation(p),box_depth(self.w,self.c,p),t,p)

    def test_roof_does_not_certify_wall_base_back_or_under_roof(self):
        self.observe(Pose(60,50,50,0,-90));m=self.s.model
        roof=(m.kind==0)&(m.height>20)
        self.assertGreater(self.s.face_seen[roof].sum(),500)
        self.assertEqual(self.s.face_seen[(m.kind>=1)&(m.kind<=4)].sum(),0)
        self.assertEqual(self.s.face_seen[m.kind==5].sum(),0)
        states=np.asarray(self.s.states()).reshape(self.w.h,self.w.w)
        self.assertEqual(states[50,60],6)
        self.assertEqual(self.s.public()['metrics']['facadeArea'],0)
        self.assertIsNone(self.s.public()['metrics']['wholeSceneKnownFraction'])

    def test_flying_around_building_reveals_separate_backside(self):
        self.observe(Pose(60,10,14,0,0));m=self.s.model
        self.assertGreater(self.s.face_seen[m.kind==3].sum(),100)
        self.assertEqual(self.s.face_seen[m.kind==4].sum(),0)
        previous=self.s.face_seen.copy();self.observe(Pose(60,90,14,180,0),2)
        self.assertGreater(self.s.face_seen[m.kind==4].sum(),100)
        self.assertTrue(self.s.face_seen[previous].all())
        self.assertFalse(self.s.face_seen[m.kind==5].any())
        self.assertGreater(self.s.public()['metrics']['facadeArea'],300)

    def test_same_xy_different_heights_remain_independent(self):
        self.observe(Pose(60,10,24,0,0));m=self.s.model
        low=(m.kind==3)&(m.height<3);high=(m.kind==3)&(m.height>18)
        self.assertTrue(self.s.face_seen[high].any());self.assertFalse(self.s.face_seen[low].any())
        self.assertTrue(self.s.face_occluded[(m.kind==0)&(m.points[:,1]>66)].any())

    def test_no_depth_no_knowledge_and_no_false_blocked_state(self):
        p=Pose(60,10,14,0,0)
        for value in (np.nan,0.,np.inf):
            self.s.observe(self.c,p,self.c.rotation(p),np.full((120,160),value),1,p)
        self.assertFalse(self.s.face_seen.any());self.assertFalse(self.s.face_occluded.any());self.assertEqual(len(self.s.voxels),0)

    def test_planner_rewards_facades_after_all_top_faces_were_observed(self):
        s=self.s;m=s.model;s.face_seen[m.kind==0]=True
        planner=BlindPlanner(self.w,self.c,Config(budget=600),Pose(60,10,20),s)
        remaining,blocked,_=planner.weights();focuses=planner.patches(remaining,blocked)
        self.assertGreater(remaining.sum(),2000);self.assertTrue(any(1<p[0][2]<20 for p in focuses))
        visible=m.predict_groups(self.c,Pose(60,10,14,0,0))
        self.assertGreater((remaining*visible).sum(),100)
        ids=m.group_first[visible];self.assertTrue((m.kind[ids]==3).any());self.assertFalse((m.kind[ids]==4).any())
        proposals,_=planner.proposals(planner.home,focuses)
        self.assertTrue(any(p[1].pitch>-25 for p in proposals))

    def test_events_store_only_new_3d_evidence_for_replay(self):
        self.observe(Pose(60,10,14,0,0));first=self.s.public(True)
        self.observe(Pose(60,90,14,180,0),2);last=self.s.public(True)
        a=set(first['events'][0]['voxelNew']);b=set(last['events'][1]['voxelNew'])
        self.assertTrue(a);self.assertTrue(b);self.assertFalse(a&b)
        self.assertEqual(a|b,set(last['surfaceCoverage']['voxelKeys']))
        self.assertTrue(set(last['events'][1]['faceNew']).isdisjoint(first['events'][0]['faceNew']))

    def test_invalid_later_frame_does_not_claim_all_historical_columns_currently_visible(self):
        p=Pose(12,50,20,0,-90);self.observe(p)
        old=self.s.coverage.last_seen.copy();seen=self.s.face_seen.copy()
        self.s.observe(self.c,p,self.c.rotation(p),np.full((120,160),np.nan),2,p)
        self.assertEqual(self.s.coverage.events[-1]['visible'],[])
        np.testing.assert_array_equal(old,self.s.coverage.last_seen)
        np.testing.assert_array_equal(seen,self.s.face_seen)


class UnderlayerStateTests(unittest.TestCase):
    def setUp(self):
        # A height prior has a raised upper surface and hypothetical lower
        # plane. Independent planar depth frames observe each height in turn.
        z=np.full((12,12),12.)
        self.w=World([0.,0.,12.,12.],1.,z,np.zeros_like(z),np.ones_like(z,bool))
        self.s=SurfaceCoverage(self.w);self.c=Camera(80,60)
        self.top=Pose(6,6,20,0,-90);self.below=Pose(6,6,6,0,-90)
        self.cell=6*12+6

    def observe(self,pose,depth,t):
        return self.s.observe(self.c,pose,self.c.rotation(pose),np.full((60,80),depth),t,pose)

    def test_unobserved_top_or_unmatched_depth_cannot_mark_lower_blue(self):
        self.assertEqual(self.s.public()['surfaceCoverage']['lowerUnseenFaces'],[])
        # A real hit above the model occludes the lower plane but does not
        # confirm the modeled top. Raw sampled columns must not imply blue.
        self.observe(self.top,7.5,1)
        self.assertTrue(self.s.sampled_columns.any())
        self.assertTrue(self.s.face_occluded.any())
        self.assertFalse(self.s.face_seen.any())
        self.assertNotIn(6,self.s.states())
        self.assertEqual(self.s.public()['surfaceCoverage']['underlayerColumns'],[])

    def test_seen_top_and_unseen_lower_have_separate_evidence_and_blue_priority(self):
        self.observe(self.top,8.,1);m=self.s.model;data=self.s.public(True)
        lower=np.asarray(data['surfaceCoverage']['lowerUnseenFaces'])
        self.assertGreater(len(lower),0)
        self.assertTrue((m.kind[lower]==5).all())
        self.assertFalse(self.s.face_seen[lower].any())
        self.assertTrue(self.s.face_seen[(m.kind==0)&(m.cells==self.cell)].all())
        self.assertTrue(self.s.current_occluded[self.cell])
        self.assertEqual(data['states'][self.cell],6)
        self.assertIn(self.cell,data['surfaceCoverage']['underlayerColumns'])
        self.assertEqual(data['metrics']['coveredArea'],float(self.s.face_seen[m.kind==0].sum()))
        # Displaying blue must not grant either ground evidence or coverage.
        self.assertFalse(self.s.coverage.seen[self.cell])
        self.assertEqual(data['metrics']['wholeSceneKnownFraction'],None)
        before=self.s.face_seen.copy();weights=self.s.planning_weights()
        self.s.public(True);self.s.states()
        np.testing.assert_array_equal(before,self.s.face_seen)
        for a,b in zip(weights,self.s.planning_weights()):np.testing.assert_array_equal(a,b)

    def test_confirmed_lower_clears_blue_without_adding_reference_area(self):
        self.observe(self.top,8.,1);first=self.s.public()
        self.observe(self.below,6.,2);last=self.s.public();m=self.s.model
        self.assertTrue(self.s.face_seen[(m.kind==5)&(m.cells==self.cell)].all())
        self.assertEqual(last['states'][self.cell],2)
        self.assertNotIn(self.cell,last['surfaceCoverage']['underlayerColumns'])
        self.assertEqual(first['metrics']['coveredArea'],last['metrics']['coveredArea'])
        self.assertEqual(first['metrics']['targetArea'],last['metrics']['targetArea'])
        self.assertLess(last['metrics']['unverifiedLowerArea'],first['metrics']['unverifiedLowerArea'])
        # Looking down from above hides the known lower layer again, but
        # current occlusion cannot undo historical lower-layer evidence.
        self.observe(self.top,8.,3)
        self.assertTrue(self.s.current_occluded[self.cell])
        self.assertEqual(self.s.states()[self.cell],2)

    def test_top_observation_does_not_mark_other_columns_blue(self):
        self.observe(Pose(3,3,14,0,-90),2.,1)
        blue=self.s.public()['surfaceCoverage']['underlayerColumns']
        self.assertGreater(len(blue),0)
        self.assertIn(3*12+3,blue)
        self.assertNotIn(10*12+10,blue)

    def test_underlayer_state_replays_from_face_events_without_future_leakage(self):
        self.observe(self.top,8.,1);first=self.s.public(True)['surfaceCoverage']
        self.observe(self.below,6.,2);last=self.s.public(True)['surfaceCoverage']
        replay=SurfaceCoverage(self.w)
        replay.face_seen[self.s.coverage.events[0]['faceNew']]=True
        snapshot=replay.public()['surfaceCoverage']
        self.assertEqual(snapshot['lowerUnseenFaces'],first['lowerUnseenFaces'])
        self.assertEqual(snapshot['underlayerColumns'],first['underlayerColumns'])
        self.assertEqual(replay.states()[self.cell],6)
        replay.face_seen[self.s.coverage.events[1]['faceNew']]=True
        snapshot=replay.public()['surfaceCoverage']
        self.assertEqual(snapshot['lowerUnseenFaces'],last['lowerUnseenFaces'])
        self.assertEqual(snapshot['underlayerColumns'],last['underlayerColumns'])
        self.assertEqual(replay.states()[self.cell],2)


if __name__=='__main__':unittest.main()

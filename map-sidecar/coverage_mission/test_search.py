import json
from pathlib import Path
import unittest
from unittest.mock import patch
import numpy as np
from .world import demo_world,World
from .m1.camera_fov import Pose,Camera
from .planner import Config
from .search import SearchState,SearchPolicy,SearchMission
from .search_targets import parse_detection,localize,load_task,IdealSyntheticDetector
from .search_benchmark import summarize,wilson


class SearchTests(unittest.TestCase):
    def setUp(self):
        self.world=demo_world('single',2);self.mask=self.world.target.ravel().copy()
        self.pose=Pose(12,50,22);self.task=dict(id='test',description='ground target')

    def state(self,scope='ground',validated=True):
        return SearchState(self.world,SearchPolicy(scope=scope),self.task,validated)

    def hit(self,point=None):return dict(valid=True,present=True,score=.95,bbox=[.1,.1,.2,.2],pointENU=point or [25,50,0])

    def test_distinct_frames_and_consistent_location(self):
        s=self.state();s.observe(self.hit(),self.mask,self.pose,1,10,180)
        s.observe(self.hit(),self.mask,self.pose,2,10,180)
        self.assertEqual(s.outcome,'searching');self.assertEqual(len(s.detections),1)
        s.observe(self.hit(),self.mask,self.pose,3,11,180)
        self.assertEqual(s.outcome,'found');self.assertEqual(s.stopped_at,3)

    def test_late_result_and_outside_roi_cannot_find(self):
        s=self.state()
        s.observe(self.hit(),self.mask,self.pose,180,1,180)
        self.assertEqual(s.processed,0)
        s.observe(self.hit([500,50,0]),self.mask,self.pose,1,2,180)
        self.assertIsNone(s.candidate)

    def test_failed_detection_does_not_credit_inspected_area(self):
        s=self.state();s.observe(dict(valid=False,error='timeout'),self.mask,self.pose,1,1,180)
        self.assertFalse(s.inspected.any());self.assertEqual(s.failures,1)

    def test_negative_requires_different_view_review(self):
        s=self.state();negative=dict(valid=True,present=False)
        s.observe(negative,self.mask,self.pose,1,1,180)
        s.observe(negative,self.mask,self.pose,2,2,180)
        self.assertEqual(s.outcome,'searching');self.assertFalse(s.reviewed.any())
        s.observe(negative,self.mask,Pose(15,50,22),3,3,180)
        self.assertEqual(s.outcome,'cleared_no_detection')

    def test_ground_cannot_clear_general_target_or_unvalidated_detector(self):
        for s in (self.state('general'),self.state(validated=False)):
            s.observe(dict(valid=True,present=False),self.mask,self.pose,1,1,180)
            s.observe(dict(valid=True,present=False),self.mask,Pose(15,50,22),2,2,180)
            self.assertEqual(s.outcome,'searching');self.assertTrue(s.gates())

    def test_unknown_area_not_deleted_from_denominator(self):
        self.world.known[:10,:]=False
        s=self.state();negative=dict(valid=True,present=False)
        s.observe(negative,self.mask,self.pose,1,1,180)
        s.observe(negative,self.mask,Pose(15,50,22),2,2,180)
        self.assertEqual(s.outcome,'searching');self.assertLess(s.public()['inspectedCoverage'],.98)

    def test_false_positive_different_objects_or_missing_frame_reset(self):
        s=self.state();s.observe(self.hit(),self.mask,self.pose,1,1,180)
        s.observe(self.hit([100,20,0]),self.mask,self.pose,2,2,180)
        self.assertEqual(s.candidate['count'],1)
        s.observe(dict(valid=True,present=False),self.mask,self.pose,3,3,180)
        s.observe(self.hit([100,20,0]),self.mask,self.pose,4,4,180)
        self.assertEqual(s.outcome,'searching')

    def test_found_freezes_coverage_and_retains_return_trajectory(self):
        class Detector:
            negative_validated=False
            def detect(_,frame,timeout):return self.hit()
        m=SearchMission(self.world,Config(budget=30),detector=Detector(),task=self.task)
        m.tick();m.tick()
        self.assertEqual(m.search.outcome,'found')
        frames=len(m.coverage.events)
        for _ in range(3):m.tick()
        self.assertEqual(len(m.coverage.events),frames)
        self.assertEqual(m.status,'complete')

    def test_budget_accounts_for_inference_and_rejects_late_positive(self):
        class Detector:
            negative_validated=False
            def detect(_,frame,timeout):return self.hit()
        m=SearchMission(self.world,Config(budget=10,reserve=0),detector=Detector(),task=self.task)
        with patch('coverage_mission.search.time.perf_counter',side_effect=[10.,21.]):m.tick()
        self.assertEqual(m.search.outcome,'inconclusive');self.assertEqual(len(m.search.detections),0)
        self.assertFalse(m.coverage.seen.any())

    def test_parser_rejects_hallucinated_or_pixel_coordinate_boxes(self):
        self.assertFalse(parse_detection('{"present":false}')['present'])
        for value in ['{"present":"true"}', '{"present":true,"score":0.9,"bbox":[20,20,50,50]}',
                      '{"present":true,"score":true,"bbox":[0.1,0.1,0.5,0.5]}',
                      '{"present":true,"score":0.9,"bbox":[0.5,0.1,0.1,0.5]}']:
            with self.assertRaises(ValueError):parse_detection(value)

    def test_depth_localizes_box_in_enu(self):
        camera=Camera(64,48);pose=Pose(0,0,20,0,-90)
        frame=dict(depth=np.full((48,64),20.),camera=camera,pose=pose,R=camera.rotation(pose))
        result=localize(dict(present=True,bbox=[.4,.4,.6,.6]),frame)
        np.testing.assert_allclose(result['pointENU'],[0,0,0],atol=1e-8)

    def test_explicit_box_coordinate_formats_have_same_normalized_result(self):
        a=parse_detection('{"present":true,"score":0.9,"bbox_format":"pixels","bbox":[64,96,320,288]}',(640,480))
        b=parse_detection('{"present":true,"score":0.9,"bbox_format":"1000","bbox":[100,200,500,600]}',(640,480))
        np.testing.assert_allclose(a['bbox'],[.1,.2,.5,.6]);np.testing.assert_allclose(a['bbox'],b['bbox'])

    def test_task_loader_does_not_expose_truth(self):
        task=load_task(Path(__file__).resolve().parents[1],'1','Scene1')
        self.assertNotIn('target_pos',task);self.assertNotIn('initial_pos',task)
        self.assertIn('CENTRAL',task['description'])
        with self.assertRaises(ValueError):load_task(Path(__file__).resolve().parents[1],'1','Scene2')

    def test_synthetic_cannot_recommend_real_budget(self):
        rows=[dict(strategy='dynamic',budget=b,scenario='one',pairId=i,targetPresent=p,outcome='found' if p else 'cleared_no_detection',
                   searchStoppedAt=10,coverage=1.,sensorMode='ideal-synthetic',presenceVerified=True,runStatus='complete')
              for b in (180,300,600) for i in range(100) for p in (True,False)]
        self.assertIsNone(summarize(rows)['recommendedSeconds']['dynamic'])
        for row in rows:row['sensorMode']='live-control'
        self.assertEqual(summarize(rows)['recommendedSeconds']['dynamic'],180)
        self.assertGreater(wilson(0,30)[1],.05)
        self.assertLess(wilson(0,100)[1],.05)

    def test_unpaired_or_insufficient_negative_trials_cannot_recommend(self):
        rows=[dict(strategy='dynamic',budget=b,scenario='one',pairId=i+(b==600),targetPresent=p,outcome='found' if p else 'cleared_no_detection',
                   searchStoppedAt=10,coverage=1.,sensorMode='live-control',presenceVerified=True,runStatus='complete')
              for b in (180,300,600) for i in range(100) for p in (True,False)]
        self.assertIsNone(summarize(rows)['recommendedSeconds']['dynamic'])


if __name__=='__main__':unittest.main()

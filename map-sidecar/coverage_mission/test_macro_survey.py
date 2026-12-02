import unittest
from unittest.mock import Mock,patch
from types import SimpleNamespace as NS
import numpy as np
from .macro_survey import MacroSurvey
from .blind_planner import BlindPlanner
from .surface_coverage import SurfaceCoverage
from .world import World
from .planner import Config
from .m1.camera_fov import Pose,Camera
from .mission import Mission


class MacroSurveyTests(unittest.TestCase):
    def test_service_requires_local_evidence_valid_detection_and_distinct_views(self):
        s=MacroSurvey([0,0,200,200]);p=Pose(30,30,20)
        s.begin(p,0);s.observe(p,1,500,False);s.observe(p,2,0,True)
        self.assertFalse(s.sectors[0]['basicObserved'])
        s.observe(p,3,8);s.observe(p,4,800)
        self.assertFalse(s.sectors[0]['basicObserved'])
        snapshot=s.public();s.observe(Pose(30,30,20,p.yaw+60,p.pitch),5,8)
        self.assertTrue(s.sectors[0]['basicObserved']);self.assertTrue(s.consume_replan())
        self.assertFalse(s.consume_replan());self.assertFalse(snapshot['sectors'][0]['basicObserved'])
        self.assertEqual(s.public()['servedCount'],1)

    def test_boundary_pass_and_distant_look_do_not_serve_other_sectors(self):
        s=MacroSurvey([0,0,200,200])
        for i in range(3):s.observe(Pose(99,30,20,i*90),i+1,500)
        self.assertEqual(s.public()['servedCount'],0)
        for i in range(2):s.observe(Pose(30,30,20,i*90),i+5,500)
        self.assertTrue(s.sectors[0]['basicObserved'])
        self.assertFalse(s.sectors[2]['basicObserved'])

    def test_next_view_must_offer_a_distinct_basic_observation(self):
        s=MacroSurvey([0,0,200,200]);pose=Pose(30,30,20)
        s.observe(pose,1,8)
        self.assertFalse(s.useful(Pose(30,30,26,pose.yaw,pose.pitch)))
        self.assertTrue(s.useful(Pose(30,30,20,pose.yaw+60,pose.pitch)))
        self.assertTrue(s.useful(Pose(43,30,20,pose.yaw,pose.pitch)))

    def test_all_sectors_receive_opportunity_before_refinement(self):
        s=MacroSurvey([0,0,200,200])
        for index,(x,y) in enumerate([(30,30),(130,30),(30,130),(130,130)]):
            self.assertEqual(s.phase,'sector_survey')
            for i in range(2):s.observe(Pose(x,y,20,i*90),index*10+i+1,10)
        self.assertEqual(s.phase,'blind_refinement')
        self.assertEqual(s.public()['servedCount'],4)

    def planner(self):
        z=np.zeros((80,80));w=World([0,0,160,160],2,z,z.copy(),np.ones_like(z,bool))
        s=SurfaceCoverage(w);p=BlindPlanner(w,Camera(),Config(budget=1200),Pose(30,30,20),s)
        p.survey.enabled=True
        return s,p

    def serve(self,p,x,y,t=0):
        for i in range(2):p.survey.observe(Pose(x,y,20,i*90),t+i+1,8)

    def test_served_sector_cannot_win_with_arbitrarily_high_gain(self):
        s,p=self.planner();self.serve(p,30,30)
        visited=Pose(40,30,20,0,-50);unvisited=Pose(130,30,20,0,-50)
        proposals=[(1.,x,'unseen_patch',1000.) for x in (visited,unvisited)]
        mask=np.ones(len(s.model.group_first),bool)
        with patch.object(p,'proposals',return_value=(proposals,2)),patch.object(s.model,'predict_groups',return_value=mask):
            option=p.choose(s.coverage,p.home,10)
        self.assertIsNotNone(option);self.assertEqual(option['pose'],unvisited)
        self.assertEqual(option['kind'],'sector_survey_view')
        self.assertFalse(s.face_seen.any())

    def test_first_pass_chooses_quick_opportunity_before_far_high_gain(self):
        s,p=self.planner();self.serve(p,30,30)
        near=Pose(100,30,20,0,-50);far=Pose(140,140,20,0,-50)
        proposals=[(1.,x,'unseen_patch',1000.) for x in (far,near)]
        def prediction(camera,pose):
            selected=np.ones(len(s.model.group_first),bool)
            if pose==near:
                selected &= p._group_sectors==p.survey.key(near.position)
            return selected
        with patch.object(p,'proposals',return_value=(proposals,2)),patch.object(s.model,'predict_groups',side_effect=prediction):
            option=p.choose(s.coverage,p.home,10)
        self.assertEqual(option['pose'],near)

    def test_refinement_can_return_to_previously_served_sector(self):
        s,p=self.planner()
        for i,(x,y) in enumerate([(30,30),(130,30),(30,130),(130,130)]):self.serve(p,x,y,i*10)
        target=Pose(45,30,20,0,-50);mask=np.ones(len(s.model.group_first),bool)
        with patch.object(p,'proposals',return_value=([(1.,target,'unseen_patch',1000.)],1)),patch.object(s.model,'predict_groups',return_value=mask):
            option=p.choose(s.coverage,p.home,50)
        self.assertEqual(option['pose'],target);self.assertNotEqual(option['kind'],'sector_survey_view')

    def test_seen_geometry_does_not_replace_valid_search_views(self):
        s,p=self.planner();s.face_seen[:]=True
        option=p.choose(s.coverage,p.home,10)
        self.assertIsNotNone(option);self.assertEqual(option['kind'],'sector_survey_view')
        self.assertEqual(option['referenceGain'],0.);self.assertEqual(option['gain'],0.)
        self.assertEqual(p.survey.public()['servedCount'],0)

    def test_observation_must_confirm_surfaces_inside_vehicle_sector(self):
        s,p=self.planner();pose=Pose(30,30,20)
        s.last_observation=dict(t=1,newReferenceArea=0.,newSurfaceVoxels=500,detectorValid=True)
        s.face_visible[:]=p._face_sectors==3
        p.observed(pose,500);s.last_observation['t']=2
        p.observed(Pose(30,30,20,pose.yaw+90),500)
        self.assertEqual(p.survey.public()['servedCount'],0)
        s.face_visible[:]=p._face_sectors==0
        for i in range(2):
            s.last_observation['t']=3+i;p.observed(Pose(30,30,20,i*90),500)
        self.assertEqual(p.survey.public()['servedCount'],1)

    def test_sector_transition_preserves_return_and_target_confirmation(self):
        m=NS(returning=False,status='running',verify_remaining=0,elapsed=20,pending=[1],plan=[2],
             planner=Mock(),adapter=Mock())
        m.planner.consume_survey_replan.return_value=True
        for field in ('returning','verify_remaining'):
            setattr(m,field,True);Mission.replan_after_sector_observation(m)
            self.assertEqual(m.pending,[1]);m.planner.consume_survey_replan.assert_not_called()
            setattr(m,field,False)
        Mission.replan_after_sector_observation(m)
        self.assertEqual(m.pending,[]);m.adapter.hold.assert_called_once()
        m.planner.complete_view.assert_called_once_with(20,completed=False)


if __name__=='__main__':unittest.main()

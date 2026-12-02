import json
from pathlib import Path
import tempfile
import threading
import unittest
import time
from urllib.request import Request,urlopen,ProxyHandler,build_opener
from urllib.error import HTTPError
import numpy as np
from .world import demo_world,World
from .m1.camera_fov import Camera,Pose
from .m1.visibility_engine import line_of_sight
from .m1.online_predictor import predict,confirm_depth
from .oracle import analytic_visibility
from .coverage import Coverage
from .planner import Planner,Config
from .mission import Mission
from .server import Manager,create_server

class VisibilityTests(unittest.TestCase):
    def test_camera_axes_and_behind_camera(self):
        c=Camera();p=Pose(0,0,20,0,-90)
        fov,quality,uv,depth,_=c.project(np.array([[0,0,0],[0,0,40],[200,0,0]],float),p)
        self.assertEqual(fov.tolist(),[True,False,False]);np.testing.assert_allclose(uv[0],[(c.width-1)/2,(c.height-1)/2])

    def test_building_blind_region_requires_translation(self):
        w=demo_world('single');target=np.array([[76,50,0.]])
        hidden,_=line_of_sight(w,[12,50,22],target);visible,_=line_of_sight(w,[100,50,22],target)
        self.assertFalse(hidden[0]);self.assertTrue(visible[0])

    def test_roof_never_counts_as_ground(self):
        w=demo_world('single');los,_=line_of_sight(w,[60,50,50],np.array([[60,50,0.]]));self.assertFalse(los[0])

    def test_unknown_is_not_free_space(self):
        w=demo_world('single');w.surface[:,25]=np.nan
        visible,unknown=line_of_sight(w,[12,50,22],np.array([[35,50,0.]]))
        self.assertFalse(visible[0]);self.assertTrue(unknown[0])

    def test_supercover_matches_independent_boxes(self):
        w=demo_world();c=Camera();rng=np.random.default_rng(14)
        for _ in range(22):
            p=Pose(float(rng.uniform(5,115)),float(rng.uniform(5,95)),float(rng.uniform(32,58)),float(rng.uniform(0,360)),float(rng.uniform(-80,-25)))
            pred=predict(w,c,p);truth=analytic_visibility(w,c,p)
            self.assertEqual(int((pred['visible']&~truth).sum()),0,'False visibility at a building edge')

    def test_real_depth_requires_four_valid_samples(self):
        prediction=dict(visible=np.array([True,True]),uv=np.array([[1.2,1.2],[4.2,4.2]]),depth=np.array([10.,10.]))
        depth=np.full((8,8),10.);depth[2,2]=3
        self.assertEqual(confirm_depth(prediction,depth).tolist(),[False,True])
        depth[5,5]=np.nan;self.assertFalse(confirm_depth(prediction,depth).any())

class CoverageTests(unittest.TestCase):
    def test_seen_never_reverts_when_occluded(self):
        w=demo_world();c=Coverage(w);n=w.w*w.h;p={k:np.zeros(n,bool) for k in ['visible','blocked','unknown']};p['visible'][0]=True
        c.observe(p,p['visible'],1,Pose(12,50,22));p['visible'][0]=False;p['blocked'][0]=True
        c.observe(p,p['visible'],2,Pose(12,50,22));self.assertEqual(c.states()[0],2);self.assertEqual(c.seen.sum(),1)

    def test_unknown_stays_in_denominator(self):
        w=demo_world();w.known[0,0]=False;c=Coverage(w)
        self.assertEqual(c.metrics()['targetArea'],10008);self.assertEqual(c.metrics()['unknownArea'],1)

    def test_sample_deduplication_and_timestamps(self):
        w=demo_world();c=Coverage(w);p=predict(w,Camera(),Pose(12,50,22))
        c.observe(p,p['visible'],1,Pose(12,50,22));first=c.metrics()['coveredArea']
        c.observe(p,p['visible'],2,Pose(12,50,22));self.assertEqual(c.metrics()['coveredArea'],first)
        self.assertEqual(len(c.events[1]['new']),0);self.assertAlmostEqual(c.metrics()['repeatRatio'],.5)

class PlannerTests(unittest.TestCase):
    def test_route_goes_around_building(self):
        w=demo_world('single');p=Planner(w,Camera(),Config(),Pose(12,50,22))
        route=p.path([12,50,22],[104,50,22]);self.assertIsNotNone(route);self.assertGreater(len(route),2)
        for a,b in zip(route,route[1:]): self.assertTrue(p.safe_segment(a,b))

    def test_unknown_and_height_limits_rejected(self):
        w=demo_world();w.surface[:,30:34]=np.nan;p=Planner(w,Camera(),Config(),Pose(12,50,22))
        self.assertFalse(p.safe_segment([12,50,22],[38,50,22]));self.assertFalse(p.safe_segment([12,50,22],[12,50,61]))

    def test_timed_out_path_does_not_poison_route_cache(self):
        p=Planner(demo_world('single'),Camera(),Config(),Pose(12,50,22))
        self.assertIsNone(p.path([12,50,22],[104,50,22],time.perf_counter()-1))
        self.assertIsNotNone(p.path([12,50,22],[104,50,22]))

    def test_short_budget_keeps_return_reserve(self):
        m=Mission(demo_world('single',2),Config(budget=15))
        while m.status not in ('complete','error'): m.tick()
        self.assertLessEqual(m.elapsed,15);self.assertLess(np.linalg.norm(m.pose.position-m.home.position),.01)

    def test_no_flight_occurs_in_real_map_preview(self):
        w=demo_world();w.metadata['source']='atlas';m=Mission(w);m.tick()
        self.assertEqual(m.status,'preview');self.assertFalse(m.coverage.seen.any())

    def test_run_serializes_finite_replay(self):
        m=Mission(demo_world('single',2),Config(budget=12),strategy='rotate')
        while m.status!='complete':m.tick()
        data=m.public(True);json.dumps(data,allow_nan=False)
        self.assertGreater(len(data['events']),1);self.assertLessEqual(data['metrics']['elapsed'],12)

class ApiTests(unittest.TestCase):
    def setUp(self):
        self.temp=tempfile.TemporaryDirectory();self.manager=Manager(Path(self.temp.name));self.server=create_server(0,self.manager)
        self.thread=threading.Thread(target=self.server.serve_forever,daemon=True);self.thread.start()
        self.url='http://127.0.0.1:'+str(self.server.server_port);self.opener=build_opener(ProxyHandler({}))
    def tearDown(self):
        self.server.shutdown();self.server.server_close();self.thread.join();self.temp.cleanup()
    def request(self,path,data=None,origin=None):
        headers={'Content-Type':'application/json'}
        if origin:headers['Origin']=origin
        req=Request(self.url+path,data=json.dumps(data).encode() if data is not None else None,headers=headers)
        return self.opener.open(req,timeout=10)
    def test_initial_world_is_unscanned(self):
        with self.request('/api/coverage/world') as r: data=json.load(r)
        self.assertEqual(data['metrics']['coveredArea'],0);self.assertEqual(data['world']['metadata']['source'],'synthetic')
    def test_cross_origin_cannot_start_flight(self):
        with self.assertRaises(HTTPError) as err:self.request('/api/coverage/live',{'control':True},'http://evil.example')
        self.assertEqual(err.exception.code,403)
    def test_invalid_configuration_is_atomic(self):
        old=self.manager.mission.id
        with self.assertRaises(HTTPError):self.request('/api/coverage/configure',{'budget':-1})
        self.assertEqual(self.manager.mission.id,old)
    def test_unrecognized_routes_do_not_serve_disk(self):
        with self.assertRaises(HTTPError) as err:self.request('/../../airsim-settings.json')
        self.assertEqual(err.exception.code,404)

if __name__=='__main__':unittest.main()

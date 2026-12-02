import json
from pathlib import Path
import tempfile
import time
import unittest
from concurrent.futures import ThreadPoolExecutor
import numpy as np
from .world import demo_world
from .mission import Mission
from .search import SearchMission,SearchPolicy
from .search_targets import IdealSyntheticDetector
from .live_feed import LivePublisher,LiveReader,import_completed
from .m1.camera_fov import Pose


class LiveFeedTests(unittest.TestCase):
    def test_recovery_heartbeat_and_movement_publish_without_tempfile_races(self):
        with tempfile.TemporaryDirectory() as tmp:
            m=Mission(demo_world('single',2));publisher=LivePublisher(tmp,m)
            with ThreadPoolExecutor(max_workers=2) as pool:
                futures=[pool.submit(publisher.publish,'landing',True) for _ in range(12)]
                for future in futures:future.result()
            self.assertEqual(publisher.warning,'')
            self.assertEqual(LiveReader(tmp).state()['id'],m.id)

    def test_snapshot_keeps_cli_id_coverage_and_world(self):
        with tempfile.TemporaryDirectory() as tmp:
            m=Mission(demo_world('single',2));m.tick()
            publisher=LivePublisher(tmp,m);publisher.publish(force=True)
            data=LiveReader(tmp).state(True)
            self.assertEqual(data['id'],m.id);self.assertGreater(data['metrics']['coveredArea'],0)
            self.assertEqual(data['world']['bounds'],m.world.bounds);self.assertTrue(data['workerActive'])
            m.finish('complete','returned_home');publisher.finish(dict(groundContact=True,disarmed=True,apiControl=False))
            self.assertFalse(LiveReader(tmp).state()['workerActive'])
            self.assertTrue(LiveReader(tmp).state()['landing']['groundContact'])
            self.assertEqual(json.loads(LiveReader(tmp).replay())['id'],m.id)

    def test_existing_record_import_does_not_rewrite_outcome(self):
        with tempfile.TemporaryDirectory() as tmp:
            w=demo_world('single',2)
            m=SearchMission(w,detector=IdealSyntheticDetector(w),task=dict(id='fixture'),policy=SearchPolicy(scope='ground'))
            m.tick();m.finish('complete','time_budget');source=m.save(Path(tmp)/'original');original=source.read_bytes()
            import_completed(tmp,source);data=LiveReader(tmp).state(True)
            self.assertEqual(data['search']['outcome'],'inconclusive');self.assertEqual(data['id'],m.id)
            self.assertEqual(source.read_bytes(),original)
            self.assertFalse(data['workerActive'])

    def test_stale_snapshot_is_not_an_active_controller(self):
        with tempfile.TemporaryDirectory() as tmp:
            m=Mission(demo_world());pub=LivePublisher(tmp,m);pub.publish(force=True)
            path=pub.folder/'state.json';data=json.loads(path.read_text(encoding='utf-8'));data['updatedAt']=time.time()-100
            path.write_text(json.dumps(data),encoding='utf-8');state=LiveReader(tmp).state()
            self.assertTrue(state['externalStale']);self.assertFalse(state['workerActive'])

    def test_malicious_record_path_is_rejected(self):
        with tempfile.TemporaryDirectory() as tmp:
            base=Path(tmp)/'coverage_runs/cli-live';base.mkdir(parents=True)
            (base/'latest.json').write_text('{"id":"../secrets"}',encoding='utf-8')
            with self.assertRaises(ValueError):LiveReader(tmp).state()


class CandidateViewTests(unittest.TestCase):
    def test_verification_centres_observed_candidate_without_translation(self):
        w=demo_world('single',2);m=SearchMission(w,detector=IdealSyntheticDetector(w),task=dict(id='fixture'))
        m.verify_hint=dict(pointENU=[30,65,5]);m.queue_verification();pose=m.pending[0][0]
        np.testing.assert_allclose(pose.position,m.pose.position)
        _,_,uv,depth,_=m.camera.project(np.array([[30,65,5.]]),pose)
        np.testing.assert_allclose(uv[0],m.camera.K[:2,2],atol=1e-6);self.assertGreater(depth[0],0)


if __name__=='__main__':unittest.main()

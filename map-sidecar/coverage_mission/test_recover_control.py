import contextlib
import io
import json
import os
from pathlib import Path
import tempfile
import unittest
from unittest.mock import patch,Mock
from types import SimpleNamespace

from .recover_control import recovery_record,readonly_bridge,assert_no_controller,validate_pose,validate_recovery_pose,search_hash,recovery_lock
from .search_cli import main,parse_args
from .world import demo_world
from .planner import Config,Planner
from .m1.camera_fov import Camera,Pose


class RecoverControlTests(unittest.TestCase):
    def fixture(self,root,**changes):
        data=dict(id='recorded-flight',mode='live-control',status='complete',search=dict(outcome='inconclusive'),
                  landing=None,finalResult=dict(landingError='drift'))
        data.update(changes)
        (root/'coverage_runs/cli-live').mkdir(parents=True)
        (root/'coverage_runs/search').mkdir(parents=True)
        (root/'coverage_runs/cli-live/latest.json').write_text(json.dumps(dict(id=data['id'],phase='landing',updatedAt=100)))
        (root/'coverage_runs/search/recorded-flight.json').write_text(json.dumps(data))
        return data

    def test_only_stale_finished_search_with_unresolved_landing_is_eligible(self):
        with tempfile.TemporaryDirectory() as tmp:
            root=Path(tmp);expected=self.fixture(root)
            _,data,_=recovery_record(root,200);self.assertEqual(data,expected)
            with self.assertRaisesRegex(RuntimeError,'still publishing'):recovery_record(root,120)
        for change in (dict(status='running'),dict(mode='synthetic'),dict(landing=dict(apiControl=False))):
            with tempfile.TemporaryDirectory() as tmp:
                root=Path(tmp);self.fixture(root,**change)
                with self.subTest(change=change),self.assertRaises(RuntimeError):recovery_record(root,200)

    def test_unknown_rpc_owner_and_other_search_process_block_recovery(self):
        root=Path.cwd();bridge='"python.exe" -u "'+str(root/'airsim_bridge.py')+'" --port 41451'
        self.assertTrue(readonly_bridge(bridge,root))
        assert_no_controller([dict(pid=1,command=bridge),dict(pid=2,command='search_main.py --recover')],root,pid=2)
        for command in ('python.exe search_main.py 90','python.exe -m coverage_mission.server','',
                        'python.exe -c "'+str(root/'airsim_bridge.py')+'"'):
            with self.subTest(command=command),self.assertRaisesRegex(RuntimeError,'PID 3'):
                assert_no_controller([dict(pid=3,command=command)],root,pid=2)

    def test_position_or_map_mismatch_cannot_adopt_an_unrelated_aircraft(self):
        pose=Pose(12,50,20);planner=Planner(demo_world('single'),Camera(),Config(),pose)
        data=dict(pose=pose.public());validate_pose(data,pose,planner)
        with self.assertRaisesRegex(RuntimeError,'position'):validate_pose(data,Pose(20,50,20),planner)
        with self.assertRaisesRegex(RuntimeError,'clearance'):validate_pose(dict(pose=Pose(60,50,20).public()),Pose(60,50,20),planner)

    def test_recovery_hash_preserves_search_observations_but_allows_landing_metadata(self):
        data=dict(search=dict(outcome='inconclusive'),metrics=dict(elapsed=300),trail=[[1,2,3]],events=[1])
        original=search_hash(data);data.update(landing=dict(groundContact=True),landingDiagnostics=[1])
        self.assertEqual(original,search_hash(data))
        data['metrics']['elapsed']=301;self.assertNotEqual(original,search_hash(data))

    def test_interrupted_descent_requires_same_column_stopped_vehicle_and_live_ground(self):
        pose=Pose(12,50,.4);data=dict(pose=Pose(12,50,20).public())
        planner=Mock();planner.safe_segment.return_value=False
        adapter=Mock();adapter.vehicle='';adapter._landing_map_ground.return_value=.56
        adapter._measure_landing.return_value=(.1,dict(frames=3))
        velocity=SimpleNamespace(x_val=0.,y_val=0.,z_val=0.)
        adapter.client.getMultirotorState.return_value=SimpleNamespace(
            kinematics_estimated=SimpleNamespace(linear_velocity=velocity))
        report=validate_recovery_pose(data,pose,planner,adapter)
        self.assertEqual(report['reason'],'interrupted_near_ground_descent')
        for wrong in (Pose(12.3,50,.4),Pose(12,50,3),Pose(12,50,25)):
            with self.subTest(pose=wrong),self.assertRaises(RuntimeError):
                validate_recovery_pose(data,wrong,planner,adapter)
        velocity.z_val=.2
        with self.assertRaises(RuntimeError):validate_recovery_pose(data,pose,planner,adapter)
        velocity.z_val=0
        adapter._measure_landing.side_effect=RuntimeError('uneven surface')
        with self.assertRaisesRegex(RuntimeError,'uneven'):validate_recovery_pose(data,pose,planner,adapter)

    def test_recovery_checkpoint_is_checked_instead_of_old_search_altitude(self):
        pose=Pose(12,50,5);planner=Mock();planner.safe_segment.return_value=True
        data=dict(pose=Pose(12,50,20).public(),landingRecoveryPose=pose.public())
        validate_pose(data,pose,planner)
        with self.assertRaisesRegex(RuntimeError,'position'):validate_pose(data,Pose(12,50,20),planner)

    @unittest.skipUnless(os.name=='nt','Windows recovery file lock')
    def test_two_recovery_processes_cannot_hold_the_same_recovery_lock(self):
        with tempfile.TemporaryDirectory() as tmp:
            with recovery_lock(Path(tmp)):
                with self.assertRaisesRegex(RuntimeError,'already running'):
                    with recovery_lock(Path(tmp)):pass
            with recovery_lock(Path(tmp)):pass

    def test_recover_cli_is_standalone_and_never_starts_new_search(self):
        defaults=dict(default_mode='fly',default_start='dataset',default_budget=600)
        a,_=parse_args(['--recover'],**defaults);self.assertTrue(a.recover)
        for argv in (['90','--recover'],['--recover','--check'],['--recover','--list-scenes']):
            with contextlib.redirect_stderr(io.StringIO()),self.assertRaises(SystemExit):parse_args(argv,**defaults)
        with patch('coverage_mission.recover_control.recover_previous') as recover,\
             patch('coverage_mission.search_cli.selected_task_world') as select,\
             patch('coverage_mission.search_cli.SearchMission') as search:
            main(['--recover'],**defaults)
            recover.assert_called_once();select.assert_not_called();search.assert_not_called()


if __name__=='__main__':unittest.main()

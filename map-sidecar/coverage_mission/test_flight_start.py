import tempfile
import json
import sys
import threading
import time
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import Mock,patch
import unittest
import numpy as np
from .world import World,demo_world
from .planner import Planner,Config
from .m1.camera_fov import Camera,Pose
from .flight_start import dataset_ground_candidates,ground_contact_anchor,takeoff_target
from .airsim_adapter import AirSimAdapter


class ReviewedGroundTests(unittest.TestCase):
    def setUp(self):
        # Recorded Scene1 heights, with the original 0.5 m cell size.
        ground = np.full((24, 24), .188)
        surface = np.ones_like(ground)
        target = np.ones_like(ground, dtype=bool)
        self.world = World([0., 0., 12., 12.], .5, surface, ground, target)
        self.world.calibration_labels = np.ones_like(ground, dtype=np.uint8)
        self.world.reviewed_vertical_upper = np.full_like(ground, .478)
        self.pose = Pose(6.25, 5.25, .349)
        self.planner = Planner(self.world, Camera(), Config(), self.pose)
        self.nav = World(self.world.bounds, .5, surface.copy(), ground.copy(), target)
        self.planner.navigation = self.nav
        self.collision = SimpleNamespace(
            time_stamp=42, normal=SimpleNamespace(z_val=-1.),
            position=SimpleNamespace(x_val=5.25, y_val=6.25, z_val=-.349),
            impact_point=SimpleNamespace(x_val=5.25, y_val=6.25, z_val=-.188))
        self.initial_ned = [5.25, 6.25, -30., 0., 0., 0.]

    def test_reviewed_column_allows_parked_start_and_local_contact(self):
        anchor = ground_contact_anchor(self.planner, self.pose, self.collision)
        self.assertIsNotNone(anchor)
        for contact in (None, anchor):
            target, ground = takeoff_target(self.planner, self.pose, 30., contact)
            self.assertAlmostEqual(ground, .188)
            self.assertAlmostEqual(target.z, 30.188)
        candidate = next(dataset_ground_candidates(self.planner, self.initial_ned, 30., max_offset=0))
        self.assertEqual(candidate[1]['horizontalAdjustmentMetres'], 0.)
        self.assertEqual(self.nav.sample([self.pose.position[:2]], self.planner.cfg.clearance)[0], 1.)
        np.testing.assert_array_equal(self.world.surface, np.ones_like(self.world.surface))

    def assert_parked_start_refused(self):
        self.assertIsNone(ground_contact_anchor(self.planner, self.pose, self.collision))
        with self.assertRaises(RuntimeError):
            takeoff_target(self.planner, self.pose, 30.)
        self.assertIsNone(next(dataset_ground_candidates(self.planner, self.initial_ned, 30., max_offset=0), None))

    def test_missing_review_at_footprint_edge_keeps_raw_column(self):
        i, j = self.world.index(self.pose.position[:2])
        self.world.reviewed_vertical_upper[j + 6, i - 6] = np.nan
        self.assert_parked_start_refused()

    def test_new_navigation_obstacle_blocks_reviewed_ground(self):
        i, j = self.world.index(self.pose.position[:2])
        self.nav.surface[j, i + 1] = 5.
        self.assert_parked_start_refused()

    def test_review_preserves_landed_height_and_map_boundary_checks(self):
        for pose in (Pose(6.25, 5.25, 4.), Pose(.25, 5.25, .349)):
            with self.subTest(pose=pose), self.assertRaises(RuntimeError):
                takeoff_target(self.planner, pose, 30.)


class TakeoffTests(unittest.TestCase):
    def setUp(self):
        guard_dir = tempfile.TemporaryDirectory()
        self.addCleanup(guard_dir.cleanup)
        guard = patch('coverage_mission.exploration_live.CONTROLLER_LOCK', Path(guard_dir.name)/'controller.lock')
        guard.start()
        self.addCleanup(guard.stop)
        previous_controller = AirSimAdapter.active_controller
        self.addCleanup(setattr, AirSimAdapter, 'active_controller', previous_controller)
        AirSimAdapter.active_controller = None
        self.world=demo_world('single',1);self.planner=Planner(self.world,Camera(),Config(),Pose(12,50,20))
        self.planner.navigation=self.world
        self.pose=Pose(12,50,.3)

    def test_height_uses_calibrated_ground(self):
        self.world.ground[:]=4;self.world.surface[self.world.target]=4
        target,ground=takeoff_target(self.planner,Pose(12,50,4.3),20)
        self.assertEqual(target.z,24);self.assertEqual(ground,4)
        self.assertEqual(target.position[:2].tolist(),[12,50])

    def test_refuses_outside_roi_unknown_ground_buildings_and_bad_height(self):
        for pose,height in [(Pose(-10,50,0),20),(Pose(50,50,0),20),(self.pose,2),(self.pose,100),(Pose(12,50,25),20)]:
            with self.subTest(pose=pose,height=height):
                with self.assertRaises((ValueError,RuntimeError)):takeoff_target(self.planner,pose,height)
        self.world.surface[:,10:14]=np.inf;self.world._inflated.clear()
        with self.assertRaises(RuntimeError):takeoff_target(self.planner,self.pose,20)

    def adapter(self,folder,landed=0,owned=False):
        a=AirSimAdapter.__new__(AirSimAdapter)
        a.airsim=SimpleNamespace(LandedState=SimpleNamespace(Landed=0,Flying=1))
        a.client=Mock()
        still = SimpleNamespace(x_val=0., y_val=0., z_val=0.)
        kinematics = SimpleNamespace(position=still, linear_velocity=still)
        a.client.getMultirotorState.return_value=SimpleNamespace(landed_state=landed, timestamp=10,
                                                                kinematics_estimated=kinematics)
        a.client.simGetCollisionInfo.return_value=SimpleNamespace(time_stamp=12)
        a.client.enabled = owned
        a.client.isApiControlEnabled.side_effect = lambda **kw: a.client.enabled
        a.client.enableApiControl.side_effect = lambda value, **kw: setattr(a.client, 'enabled', value)
        a.control=False;a.vehicle='';a.camera_name='0';a.port=41451
        a.lease_path=Path(folder)/'lease.json';a._on_thread=Mock();a.vehicle_pose=Mock(return_value=self.pose)
        a.control_worker=None;a.stopped=False;a.control_stop=threading.Event()
        a.control_acquisition_pending=False
        a.landing_recovery=[];a.landing_diagnostics=[]
        return a

    def test_readonly_connection_preserves_collision_event(self):
        airsim = Mock()
        imports = dict(airsim=airsim, fast_rpc=Mock(), scene_identity=Mock())
        self.world.metadata['source'] = 'atlas'
        with patch.dict(sys.modules, imports):
            adapter = AirSimAdapter(self.world, control=False)
        airsim.MultirotorClient.return_value.simGetCollisionInfo.assert_not_called()
        airsim.MultirotorClient.return_value.enableApiControl.assert_not_called()
        self.assertEqual(adapter.initial_collision_stamp, 0)

    def test_unconfirmed_acquisition_never_arms_or_starts_motion(self):
        with tempfile.TemporaryDirectory() as folder:
            a = self.adapter(folder)
            a.client.isApiControlEnabled.side_effect = [False, False, TimeoutError(), TimeoutError(), True]
            with self.assertRaisesRegex(RuntimeError, 'unconfirmed'):
                a.start_control(self.planner, 20)
            self.assertTrue(a.control_acquisition_pending)
            self.assertFalse(a.control)
            a.client.armDisarm.assert_not_called()
            a.client.takeoffAsync.assert_not_called()
            with self.assertRaises(TimeoutError):
                a.reconcile_control_acquisition()
            self.assertTrue(a.control_acquisition_pending)
            with self.assertRaisesRegex(RuntimeError, 'pending'):
                a.start_control(self.planner, 20)
            self.assertTrue(a.reconcile_control_acquisition())
            self.assertTrue(a.landing_cleanup_pending)
            self.assertFalse(a.control_acquisition_pending)
            self.assertIsNone(a.control_worker)
            a.client.armDisarm.assert_not_called()

    def test_refused_acquisition_aborts_before_arm(self):
        with tempfile.TemporaryDirectory() as folder:
            a = self.adapter(folder)
            a.client.enableApiControl.side_effect = None
            with self.assertRaisesRegex(RuntimeError, 'did not grant'):
                a.start_control(self.planner, 20)
            self.assertFalse(a.control or a.control_acquisition_pending)
            a.client.armDisarm.assert_not_called()
            a.client.takeoffAsync.assert_not_called()

    def test_lost_enable_response_uses_readback_and_pending_rejection_never_releases(self):
        with tempfile.TemporaryDirectory() as folder:
            a = self.adapter(folder, landed=1)
            a.vehicle_pose.return_value = Pose(12, 50, 20)
            a.motion_trace = []
            a.airsim.MultirotorClient = Mock(return_value=a.client)
            a._start_control_worker = Mock()
            a.client.enableApiControl.side_effect = TimeoutError()
            a.client.isApiControlEnabled.side_effect = [False, False, None, False, False, False, True]
            with self.assertRaisesRegex(RuntimeError, 'unconfirmed'):
                a.start_control(self.planner)
            self.assertFalse(a.reconcile_control_acquisition())
            self.assertFalse(a.control_acquisition_pending)
            a._start_control_worker.assert_not_called()
            a.client.enableApiControl.assert_called_once_with(True, vehicle_name='')
            a.start_control(self.planner)
            a._start_control_worker.assert_called_once()
            self.assertTrue(a.control)
            a.client.armDisarm.assert_not_called()

    def test_replaced_and_landed_rpc_clients_close_without_additional_vehicle_commands(self):
        with tempfile.TemporaryDirectory() as folder:
            adapter = self.adapter(folder)
            old, new = adapter.client, Mock()
            adapter.airsim.MultirotorClient = Mock(return_value=new)
            adapter._replace_rpc_client(15)
            old.client.close.assert_called_once_with()
            adapter.stopped = True  # land() has already confirmed disarm and API release.
            adapter.close()
            adapter.close()
            new.client.close.assert_called_once_with()
            new.enableApiControl.assert_not_called()
            new.armDisarm.assert_not_called()
            self.assertIsNone(adapter.client)

    def test_ground_rollback_retries_lost_release_readback_without_rearming(self):
        with tempfile.TemporaryDirectory() as folder:
            a = self.adapter(folder)
            a.client.armDisarm.side_effect = [False, True]
            a.client.isApiControlEnabled.side_effect = [False, False, True, TimeoutError(), False]
            with self.assertRaisesRegex(RuntimeError, 'refused to arm'):
                a.start_control(self.planner, 20)
            self.assertTrue(a.control and a.landing_cleanup_pending)
            self.assertFalse(a.land()['apiControl'])
            self.assertFalse(a.control)
            self.assertEqual([call.args[0] for call in a.client.armDisarm.call_args_list], [True, False])
            self.assertEqual([call.args[0] for call in a.client.enableApiControl.call_args_list], [True, False])

    def test_local_handoff_requires_previous_controller_to_offer_hover(self):
        with tempfile.TemporaryDirectory() as folder:
            a = self.adapter(folder, landed=1, owned=True)
            a.vehicle_pose.return_value = Pose(12, 50, 20)
            a.motion_trace = []
            a.airsim.MultirotorClient = Mock(return_value=a.client)
            a._start_control_worker = Mock()
            old = self.adapter(folder, landed=1, owned=True)
            old.control = True
            old.control_worker = Mock()
            old.control_worker.is_alive.return_value = False
            AirSimAdapter.active_controller = old
            offer = dict(vehicle='', port=41451, created=time.time(), consumed=False, token='fixture')
            a.lease_path.write_text(json.dumps(offer))
            with self.assertRaisesRegex(RuntimeError, 'in-process'):
                a.start_control(self.planner)
            self.assertFalse(old.control_stop.is_set())
            self.assertFalse(json.loads(a.lease_path.read_text())['consumed'])
            old.stopped = True
            a.start_control(self.planner)
            self.assertFalse(old.control)
            self.assertTrue(a.control and old.control_stop.is_set())
            self.assertTrue(json.loads(a.lease_path.read_text())['consumed'])

    def test_invalid_geometry_or_existing_controller_never_arms(self):
        with tempfile.TemporaryDirectory() as folder:
            a=self.adapter(folder,owned=True)
            with self.assertRaisesRegex(RuntimeError,'Another task'):a.start_control(self.planner,20)
            a.client.enableApiControl.assert_not_called();a.client.armDisarm.assert_not_called()
            a.client.simGetCollisionInfo.assert_not_called()
            a=self.adapter(folder);a.vehicle_pose.return_value=Pose(-10,50,0)
            with self.assertRaisesRegex(RuntimeError,'outside'):a.start_control(self.planner,20)
            a.client.enableApiControl.assert_not_called();a.client.armDisarm.assert_not_called()

    def test_airborne_only_default_is_preserved(self):
        with tempfile.TemporaryDirectory() as folder:
            a=self.adapter(folder)
            with self.assertRaisesRegex(RuntimeError,'airborne'):a.start_control()
            a.client.enableApiControl.assert_not_called()

    def test_arm_failure_disarms_and_releases_only_landed_vehicle(self):
        with tempfile.TemporaryDirectory() as folder:
            a=self.adapter(folder);a.client.armDisarm.side_effect=[False,True]
            with self.assertRaisesRegex(RuntimeError,'refused to arm'):a.start_control(self.planner,20)
            self.assertFalse(a.control)
            self.assertEqual(a.client.enableApiControl.call_args_list[-1].args,(False,))
            a.client.takeoffAsync.assert_not_called()

    def test_airborne_start_does_not_arm_or_takeoff_again(self):
        with tempfile.TemporaryDirectory() as folder:
            a=self.adapter(folder,landed=1);a.vehicle_pose.return_value=Pose(12,50,20)
            a.motion_trace=[];a.collision_stamp=123;a._start_control_worker=Mock()
            a.airsim.MultirotorClient=Mock(return_value=a.client)
            ready=a.start_control(self.planner,20)
            self.assertTrue(a.control);self.assertEqual(ready.z,20)
            self.assertFalse(a.startup_report['autoTakeoff'])
            a.client.armDisarm.assert_not_called();a.client.takeoffAsync.assert_not_called()

    def test_setup_failure_retains_airborne_control(self):
        with tempfile.TemporaryDirectory() as folder:
            a=self.adapter(folder);a.client.armDisarm.return_value=False
            a.client.getMultirotorState.side_effect=[SimpleNamespace(landed_state=0),SimpleNamespace(landed_state=1)]
            a._start_control_worker=Mock()
            with self.assertRaises(RuntimeError):a.start_control(self.planner,20)
            self.assertTrue(a.control);a._start_control_worker.assert_called_once()
            self.assertEqual(len(a.client.enableApiControl.call_args_list),1)

    def test_cli_lands_if_startup_or_recording_fails(self):
        from . import search_cli
        for fail_startup in (True,False):
            with self.subTest(fail_startup=fail_startup):
                adapter=Mock(control=True);adapter.vehicle_pose.return_value=Pose(12,50,20);adapter.land.return_value={'disarmed':True}
                if fail_startup:adapter.start_control.side_effect=RuntimeError('startup settling failed')
                mission=Mock(status='complete');mission.search.outcome='inconclusive';mission.search.reason='fixture'
                mission.search.stopped_at=1.;mission.elapsed=1.;mission.save.side_effect=OSError('recording failed')
                mission.public.return_value=dict(id='fixture',status='complete',metrics=dict(elapsed=1,budget=300),
                                                 search=dict(outcome='inconclusive',reason='fixture',stoppedAt=1))
                with patch('sys.argv',['search_main.py','--mode','fly']),patch.object(search_cli,'DistrictAtlas'),\
                     patch.object(search_cli,'scene_world',return_value=self.world),patch.object(search_cli,'load_task',return_value={'id':'1','region':'Scene1'}),\
                     patch.object(search_cli,'LocalVisualDetector'),patch('coverage_mission.airsim_adapter.AirSimAdapter',return_value=adapter),\
                     patch.object(search_cli,'SearchMission',return_value=mission),patch.object(search_cli,'LivePublisher'),\
                     patch.object(search_cli,'save_result',return_value=(Path('result.json'),Path('result.txt'))) as report,patch('builtins.print'):
                    with self.assertRaises(SystemExit) as exit_context:search_cli.main()
                    self.assertEqual(exit_context.exception.code,1)
                    report.assert_called_once()
                    self.assertEqual(report.call_args.args[0]['landing'],adapter.land.return_value)
                adapter.land.assert_called_once()


if __name__=='__main__':unittest.main()

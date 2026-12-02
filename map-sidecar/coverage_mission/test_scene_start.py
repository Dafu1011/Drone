import itertools
import json
import tempfile
from pathlib import Path
from types import SimpleNamespace as NS
from unittest.mock import Mock,patch
import unittest
import numpy as np
from .world import demo_world
from .m1.camera_fov import Camera,Pose
from .planner import Planner,Config
from .flight_start import dataset_ground_start,ground_contact_anchor,takeoff_target,landing_ground_from_depth,collision_confirms_ground
from .scene_start import prepare_dataset_start,_settle_candidate
from .search_targets import load_task,load_dataset_start


class SceneStartTests(unittest.TestCase):
    def setUp(self):
        self.world=demo_world('single',1)
        self.world.calibration_labels=np.where(self.world.target,1,2)
        self.planner=Planner(self.world,Camera(),Config(),Pose(12,50,20))
        self.planner.navigation=self.world
        self.start=dict(taskId='test',region='Scene1',initialNED=[50.,12.,-30.,0.,0.,90.],source='fixture')

    def test_dataset_start_uses_ned_xy_heading_and_calibrated_height(self):
        pose,report=dataset_ground_start(self.planner,self.start['initialNED'],20)
        self.assertEqual(pose.position.tolist(),[12.,50.,.5]);self.assertEqual(pose.yaw,90)
        self.assertEqual(report['horizontalAdjustmentMetres'],0)
        self.assertEqual(report['requestedENU'],[12.,50.,30.])
        self.assertEqual(report['takeoffHeight'],20)

    def test_unknown_start_moves_only_to_nearby_known_ground(self):
        self.world.calibration_labels[50,12]=0;self.world.known[50,12]=False
        pose,report=dataset_ground_start(self.planner,self.start['initialNED'],20)
        i,j=self.world.index(pose.position[:2])
        self.assertEqual(self.world.calibration_labels[j,i],1)
        self.assertGreater(report['horizontalAdjustmentMetres'],0)
        self.assertLessEqual(report['horizontalAdjustmentMetres'],10)

    def test_outside_or_blocked_start_cannot_choose_an_unrelated_faraway_point(self):
        for ned in ([50,-10,-30,0,0,0],[50,60,-30,0,0,0]):
            with self.assertRaises(RuntimeError):dataset_ground_start(self.planner,ned,20,max_offset=10)

    def adapter(self,landed=0,owned=False):
        k=NS(position=NS(x_val=50.,y_val=12.,z_val=-.3),linear_velocity=NS(x_val=0.,y_val=0.,z_val=0.))
        c=Mock();c.getMultirotorState.return_value=NS(landed_state=landed,kinematics_estimated=k,timestamp=123)
        c.isApiControlEnabled.return_value=owned;c.armDisarm.return_value=True
        c.simIsPause.return_value=False
        c.simGetCollisionInfo.return_value=NS(time_stamp=100,normal=NS(z_val=-1.),
            position=NS(x_val=50.,y_val=12.,z_val=-.3),impact_point=NS(x_val=50.,y_val=12.,z_val=0.))
        a=NS(LandedState=NS(Landed=0,Flying=1),Vector3r=lambda *v:v,Pose=lambda *v:v,to_quaternion=lambda *v:v,KinematicsState=NS)
        return NS(client=c,airsim=a,vehicle='',control=False,_on_thread=Mock(),
                  vehicle_pose=Mock(side_effect=[Pose(-20,30,.3),Pose(12,50,.3)]),scene_setup_report=None)

    def test_airborne_or_owned_vehicle_is_never_repositioned(self):
        for adapter in (self.adapter(landed=1),self.adapter(owned=True)):
            with self.assertRaises(RuntimeError):prepare_dataset_start(adapter,self.planner,self.start,20)
            adapter.client.simSetKinematics.assert_not_called();adapter.client.enableApiControl.assert_not_called()

    def test_disarm_failure_does_not_reposition_and_releases_setup_control(self):
        adapter=self.adapter();adapter.client.armDisarm.return_value=False
        adapter.client.getRotorStates.return_value=NS(rotors=[dict(speed=100.)]*4)
        with self.assertRaisesRegex(RuntimeError,'disarmed'):prepare_dataset_start(adapter,self.planner,self.start,20)
        adapter.client.simSetKinematics.assert_not_called()
        self.assertEqual(adapter.client.enableApiControl.call_args_list[-1].args,(False,))

    def test_already_disarmed_vehicle_requires_independent_stopped_rotors(self):
        adapter=self.adapter();adapter.client.armDisarm.return_value=False
        adapter.client.getRotorStates.return_value=NS(rotors=[dict(speed=0.)]*4)
        with patch('coverage_mission.scene_start.time.monotonic',side_effect=itertools.count(0.,.2)),\
             patch('coverage_mission.scene_start.time.sleep'):
            report=prepare_dataset_start(adapter,self.planner,self.start,20)
        self.assertEqual(report['motorStopConfirmation'],'landed_and_all_rotors_stopped')
        adapter.client.simSetKinematics.assert_called_once()

    def test_success_records_setup_separately_and_never_arms(self):
        adapter=self.adapter()
        with tempfile.TemporaryDirectory() as directory,patch('coverage_mission.scene_start.time.monotonic',side_effect=itertools.count(0.,.2)),\
             patch('coverage_mission.scene_start.time.sleep'):
            audit=Path(directory)/'setup.json'
            report=prepare_dataset_start(adapter,self.planner,self.start,20,audit_path=audit)
            self.assertEqual(json.loads(audit.read_text())['status'],'ready')
        self.assertTrue(report['excludedFromSearchBudget']);self.assertTrue(report['excludedFromFlightTrajectory'])
        self.assertTrue(report['excludedFromCoverage']);self.assertTrue(report['teleportUsed'])
        self.assertEqual(report['actualGroundENU'],[12.,50.,.3])
        adapter.client.armDisarm.assert_called_once_with(False,vehicle_name='')
        adapter.client.simSetKinematics.assert_called_once()
        stopped=adapter.client.simSetKinematics.call_args.args[0]
        self.assertEqual(stopped.linear_velocity,());self.assertEqual(stopped.angular_velocity,())
        self.assertEqual([c.args[0] for c in adapter.client.simPause.call_args_list],[True,False])
        self.assertEqual(adapter.client.enableApiControl.call_args_list[-1].args,(False,))
        self.assertEqual(adapter.initial_collision_stamp,100)

    def test_unsettled_or_wrong_position_rejects_takeoff_and_releases_setup_control(self):
        adapter=self.adapter();adapter.client.getMultirotorState.return_value.kinematics_estimated.position.y_val=-20
        with patch('coverage_mission.scene_start.time.monotonic',side_effect=itertools.count(0.,3.)),\
             patch('coverage_mission.scene_start.time.sleep'):
            with self.assertRaisesRegex(RuntimeError,'did not settle'):
                prepare_dataset_start(adapter,self.planner,self.start,20)
        self.assertEqual(adapter.scene_setup_report['status'],'failed')
        self.assertEqual(adapter.client.enableApiControl.call_args_list[-1].args,(False,))
        adapter.client.takeoffAsync.assert_not_called()

    def test_live_contact_corrects_map_bias_before_settle_height_check(self):
        self.world.ground[:]=1.2;self.world.surface[self.world.target]=1.2
        self.world._inflated.clear();adapter=self.adapter()
        with patch('coverage_mission.scene_start.time.monotonic',side_effect=itertools.count(0.,.2)),\
             patch('coverage_mission.scene_start.time.sleep'):
            report=prepare_dataset_start(adapter,self.planner,self.start,20)
        self.assertEqual(report['status'],'ready')
        self.assertAlmostEqual(report['groundContactCalibration']['offset'],-1.2)
        self.assertEqual(self.world.ground[50,12],1.2)

    def test_stopped_landed_flag_without_local_contact_does_not_pass(self):
        for mode in ('missing','wall','remote','large_bias'):
            adapter=self.adapter();collision=adapter.client.simGetCollisionInfo.return_value
            if mode=='missing':collision.time_stamp=0
            elif mode=='wall':collision.normal.z_val=0
            elif mode=='remote':collision.position.x_val=100
            else:
                self.world.ground[:]=2.;self.world.surface[self.world.target]=2.;self.world._inflated.clear()
            with self.subTest(mode=mode),patch('coverage_mission.scene_start.time.monotonic',side_effect=itertools.count(0.,3.)),\
                 patch('coverage_mission.scene_start.time.sleep'),self.assertRaisesRegex(RuntimeError,'did not settle'):
                prepare_dataset_start(adapter,self.planner,self.start,20)
            adapter.client.takeoffAsync.assert_not_called()
            self.assertEqual(adapter.client.enableApiControl.call_args_list[-1].args,(False,))

    def test_live_candidate_rejection_tries_another_mapped_column(self):
        adapter=self.adapter();candidate,geometry=dataset_ground_start(self.planner,self.start['initialNED'],20)
        other=Pose(candidate.x+2,candidate.y,candidate.z,candidate.yaw,candidate.pitch)
        other_geometry=dict(geometry,horizontalAdjustmentMetres=2.,plannedGroundENU=other.position.tolist())
        state=adapter.client.getMultirotorState.return_value
        collision=adapter.client.simGetCollisionInfo.return_value
        def settle(a,p,pose,g,h,attempt):
            attempt['lastObservation']={'groundContactConfirmed':pose is other}
            if pose is candidate:raise RuntimeError('uneven contact')
            return state,other,collision,{'offset':0.}
        with patch('coverage_mission.scene_start.dataset_ground_candidates',return_value=iter([(candidate,geometry),(other,other_geometry)])),\
             patch('coverage_mission.scene_start._settle_candidate',side_effect=settle):
            report=prepare_dataset_start(adapter,self.planner,self.start,20)
        self.assertEqual(report['status'],'ready');self.assertEqual(report['horizontalAdjustmentMetres'],2.)
        self.assertEqual([x['status'] for x in report['attempts']],['rejected','ready'])
        self.assertEqual(adapter.client.simSetKinematics.call_count,2)
        adapter.client.takeoffAsync.assert_not_called()

    def test_failed_candidate_restores_previous_pose_and_resumes_physics(self):
        adapter=self.adapter()
        with patch('coverage_mission.scene_start._settle_candidate',side_effect=RuntimeError('no contact')):
            with self.assertRaisesRegex(RuntimeError,'did not settle'):
                prepare_dataset_start(adapter,self.planner,self.start,20)
        report=adapter.scene_setup_report
        self.assertEqual(report['restoredPreviousENU'],[-20,30,.3])
        self.assertLessEqual(len(report['attempts']),12)
        self.assertEqual(adapter.client.simPause.call_args.args,(False,))
        adapter.client.armDisarm.assert_called_once_with(False,vehicle_name='')

    def test_collision_event_is_not_consumed_while_physics_is_settling(self):
        adapter=self.adapter();adapter.vehicle_pose=Mock(return_value=Pose(12,50,.3))
        state=adapter.client.getMultirotorState.return_value;clock=[0.];reads=[]
        def sample(**kwargs):
            state.kinematics_estimated.linear_velocity.z_val=1. if clock[0]<.3 else 0.
            return state
        collision=adapter.client.simGetCollisionInfo.return_value
        adapter.client.getMultirotorState.side_effect=sample
        adapter.client.simGetCollisionInfo.side_effect=lambda **kwargs:(reads.append(clock[0]) or collision)
        def sleep(seconds):clock[0]+=seconds
        pose,geometry=dataset_ground_start(self.planner,self.start['initialNED'],20)
        with patch('coverage_mission.scene_start.time.monotonic',side_effect=lambda:clock[0]),\
             patch('coverage_mission.scene_start.time.sleep',side_effect=sleep):
            _settle_candidate(adapter,self.planner,pose,geometry,20,{})
        self.assertEqual(len(reads),1);self.assertGreaterEqual(reads[0],.8)

    def test_setup_loader_keeps_target_truth_out_of_search(self):
        root=Path(__file__).resolve().parents[1]
        start=load_dataset_start(root,'267','Scene3');task=load_task(root,'267','Scene3')
        self.assertEqual(start['initialNED'][:3],[6030.,-3840.,-30.])
        self.assertNotIn('target_pos',start);self.assertNotIn('target_pos',task)
        self.assertNotIn('initial_pos',task);self.assertNotIn('initialNED',task)

    def test_local_contact_corrects_takeoff_height_without_changing_map(self):
        self.world.ground[:]=1;self.world.surface[self.world.target]=1
        pose=Pose(12,50,.35)
        collision=NS(has_collided=False,impact_point=NS(x_val=50.,y_val=12.3,z_val=-.15),
                     position=NS(x_val=50.,y_val=12.,z_val=-.35),normal=NS(z_val=-1.),time_stamp=123)
        anchor=ground_contact_anchor(self.planner,pose,collision)
        target,ground=takeoff_target(self.planner,pose,20,anchor)
        self.assertAlmostEqual(target.z,20.15);self.assertAlmostEqual(ground,.15)
        self.assertEqual(self.world.ground[50,12],1.)
        collision.normal.z_val=0
        self.assertIsNone(ground_contact_anchor(self.planner,pose,collision))
        collision.normal.z_val=-1.;collision.impact_point.y_val=30
        self.assertIsNone(ground_contact_anchor(self.planner,pose,collision))
        collision.impact_point.y_val=12.3;collision.position.x_val=60
        self.assertIsNone(ground_contact_anchor(self.planner,pose,collision))

    def test_landing_depth_corrects_local_height_and_rejects_uneven_or_missing_ground(self):
        camera=Camera(64,48);pose=Pose(12,50,5.15,0,-90);R=camera.rotation(pose)
        depth=np.full((48,64),5.)
        ground,report=landing_ground_from_depth(pose,camera,R,depth,1.)
        self.assertAlmostEqual(ground,.15);self.assertGreaterEqual(report['samples'],25)
        with self.assertRaises(RuntimeError):landing_ground_from_depth(pose,camera,R,np.full_like(depth,np.nan),1.)
        depth[:,::2]=4.
        with self.assertRaises(RuntimeError):landing_ground_from_depth(pose,camera,R,depth,1.)

    def test_landing_accepts_retained_contact_but_not_stale_contact_at_other_location(self):
        collision=NS(has_collided=False,time_stamp=123,normal=NS(z_val=-1.),
                     position=NS(x_val=50.,y_val=12.,z_val=-.35),impact_point=NS(x_val=50.,y_val=12.2,z_val=-.15))
        self.assertTrue(collision_confirms_ground(collision,np.array([12,50,.35]),.27))
        self.assertFalse(collision_confirms_ground(collision,np.array([42,50,.35]),.27))
        collision.normal.z_val=0
        self.assertFalse(collision_confirms_ground(collision,np.array([12,50,.35]),.27))

    def test_scene3_known_height_corridor_keeps_clearance_and_ground_labels(self):
        from .district import DistrictAtlas
        from .search_targets import scene_world,configure_navigation
        root=Path(__file__).resolve().parents[1];world=scene_world(DistrictAtlas(root),'Scene3')
        start=Pose(-3818.86669921875,6023.95654296875,14.029169082641602)
        planner=Planner(world,Camera(),Config(),start);configure_navigation(NS(world=world,planner=planner))
        path=planner.path(start.position,[-3793.785714285714,6023.923076923077,20.0291690826416])
        self.assertIsNotNone(path)
        self.assertTrue(all(planner.safe_segment(a,b,1.) for a,b in zip(path,path[1:])))
        self.assertTrue(planner.safe_segment(start.position,start.position))
        self.assertTrue((~world.known&np.isfinite(planner.navigation.surface)).any())

    def test_planned_detour_has_tracking_room_and_can_rejoin_from_small_drift(self):
        path=self.planner.path([12.5,50.5,20],[106.5,50.5,20])
        self.assertIsNotNone(path);self.assertGreater(len(path),2)
        for a,b in zip(path,path[1:]):
            for t in np.linspace(0,1,20):
                point=np.asarray(a)*(1-t)+np.asarray(b)*t
                for offset in ([.2,.2,0],[-.2,-.2,0],[.2,-.2,0]):
                    shifted=point+offset;self.assertTrue(self.planner.safe_segment(shifted,shifted))
        start=[44.5,50.5,20]
        self.assertTrue(self.planner.safe_segment(start,start))
        self.assertFalse(self.planner.safe_segment(start,start,1.))
        connector=self.planner.path(start,[12.5,50.5,20])
        self.assertIsNotNone(connector)
        self.assertTrue(all(self.planner.safe_segment(a,b) for a,b in zip(connector,connector[1:])))

    def test_landing_projects_nadir_with_a_tilted_camera(self):
        camera=Camera(64,48);pose=Pose(12,50,5.15,0,-75);R=camera.rotation(pose)
        yy,xx=np.mgrid[:48,:64];uv=np.stack([xx.ravel(),yy.ravel(),np.ones(xx.size)])
        rays=R.T@np.linalg.solve(camera.K,uv);depth=((.15-pose.z)/rays[2]).reshape(48,64)
        ground,_=landing_ground_from_depth(pose,camera,R,depth,1.)
        self.assertAlmostEqual(ground,.15)

    def test_low_landing_camera_offset_with_map_ground_above_camera(self):
        camera=Camera(64,48);pose=Pose(12,50.46,.71,0,-120);R=camera.rotation(pose)
        yy,xx=np.mgrid[:48,:64];uv=np.stack([xx.ravel(),yy.ravel(),np.ones(xx.size)])
        rays=R.T@np.linalg.solve(camera.K,uv);depth=((.15-pose.z)/rays[2]).reshape(48,64)
        ground,_=landing_ground_from_depth(pose,camera,R,depth,1.,[12,50])
        self.assertAlmostEqual(ground,.15)


if __name__=='__main__':unittest.main()

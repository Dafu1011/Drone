import contextlib
import io
import json
import tempfile
import unittest
from pathlib import Path
from unittest.mock import Mock,patch
from types import SimpleNamespace

import numpy as np

from .airsim_adapter import AirSimAdapter
from .flight_start import LandingValidationError,landing_ground_from_depth,nearby_landing_positions
from .m1.camera_fov import Camera,Pose
from .planner import Planner,Config
from .world import demo_world
from .mission import Mission
from .live_feed import LivePublisher,LiveReader
from .result_report import build_result
from .search_cli import record_landing_failure


class LandingRecoveryTests(unittest.TestCase):
    def setUp(self):
        self.camera=Camera(128,96);self.pose=Pose(12,50,10,0,-90)
        self.R=self.camera.rotation(self.pose)
        self.depth=np.full((96,128),9.85)

    def test_full_footprint_flat_floor_and_distinct_rejection_reasons(self):
        ground,report=landing_ground_from_depth(self.pose,self.camera,self.R,self.depth,.15,require_full_footprint=True)
        self.assertAlmostEqual(ground,.15);self.assertTrue(report['fullFootprint'])
        uneven=self.depth.copy();uneven[:,::2]-=.44
        with self.assertRaises(LandingValidationError) as caught:
            landing_ground_from_depth(self.pose,self.camera,self.R,uneven,.15,require_full_footprint=True)
        self.assertEqual(caught.exception.reason,'uneven_surface')
        self.assertAlmostEqual(caught.exception.report['heightSpread'],.44)
        with self.assertRaises(LandingValidationError) as caught:
            landing_ground_from_depth(self.pose,self.camera,self.R,self.depth,3.,require_full_footprint=True)
        self.assertEqual(caught.exception.reason,'map_height_mismatch')

    def test_partial_flat_patch_is_not_a_valid_full_landing_footprint(self):
        partial=np.full_like(self.depth,np.nan);partial[45:51,61:67]=9.85
        with self.assertRaisesRegex(RuntimeError,'fully observed'):
            landing_ground_from_depth(self.pose,self.camera,self.R,partial,.15,require_full_footprint=True)

    def adapter(self):
        a=AirSimAdapter.__new__(AirSimAdapter)
        a.landing_planner=Planner(demo_world('single',1),self.camera,Config(),self.pose)
        a.vehicle_pose=Mock(return_value=self.pose);a.capture=Mock(return_value=(self.pose,self.camera,self.R,self.depth,1))
        a._landing_map_ground=Mock(return_value=.15)
        a._landing_reposition=Mock(side_effect=lambda p:p)
        a._measure_landing=Mock(return_value=(.15,{'frames':3}))
        a.landing_recovery=[];a.landing_diagnostics=[]
        return a

    def test_recovery_moves_only_to_validated_nearby_floor_then_rechecks(self):
        a=self.adapter();actual,ground,report=a._recover_landing_footprint(self.pose,RuntimeError('uneven'),None)
        self.assertGreater(np.linalg.norm(actual.position-self.pose.position),0)
        self.assertLessEqual(np.linalg.norm(actual.position-self.pose.position),1.5)
        self.assertEqual(actual.z,self.pose.z)
        a._measure_landing.assert_called_once_with(actual,.15)
        self.assertTrue(a.landing_recovery[0]['validated'])

    def test_extended_search_prefers_flat_pad_with_clear_takeoff_column(self):
        # A 2.5 m diversion can permit touchdown yet leave the next 3 m
        # takeoff footprint obstructed. The next open patch is 4.5 m away.
        for has_takeoff_pad, expected_offset in ((True, 4.5), (False, 2.5)):
            with self.subTest(has_takeoff_pad=has_takeoff_pad):
                a = self.adapter()
                def column(planner, xy, clearance):
                    minimum = 2.5 if clearance == 1. else 4.5 if has_takeoff_pad else 8.
                    return 0. if xy[0] >= self.pose.x + minimum else 2.
                with patch('coverage_mission.flight_start.ground_column_height', side_effect=column):
                    actual, _, _ = a._recover_landing_footprint(self.pose, RuntimeError('uneven'), None)
                self.assertEqual(actual, Pose(self.pose.x+expected_offset, self.pose.y, self.pose.z, 0, -90))
                self.assertEqual(a.landing_recovery[0]['takeoffColumnClear'], has_takeoff_pad)
                a.capture.assert_called_once()
                a._measure_landing.assert_called_once_with(actual, .15)

    def test_flat_current_pad_remains_available_if_no_clear_takeoff_alternative(self):
        a = self.adapter()
        with patch('coverage_mission.flight_start.ground_column_height',
                   side_effect=lambda planner, xy, clearance: 0. if clearance == 1. else 2.):
            expected = (.15, {'frames': 3})
            actual, measured, report = a._recover_landing_footprint(
                self.pose, RuntimeError('obstructed takeoff column'), None, validated_origin=expected)
        self.assertEqual(actual, self.pose)
        self.assertEqual((measured, report), expected)
        a._landing_reposition.assert_not_called()

    def test_reposition_depth_guard_rejects_misaligned_frame_before_moving_and_restores_nadir(self):
        a = self.adapter()
        a.depth_guard_enabled = True
        a.depth_guard_clearance = 3.
        a.target = self.pose
        a.camera_name, a.vehicle, a.client = '0', '', Mock()
        a.airsim = SimpleNamespace(Vector3r=lambda: (), Pose=lambda xyz, q: q,
                                   to_quaternion=lambda pitch, roll, yaw: (pitch, roll, yaw))
        # The camera still returned its downward view after being aimed east:
        # the guard must refuse to command a 2.5 m movement on that exposure.
        target = Pose(self.pose.x+2.5, self.pose.y, self.pose.z, self.pose.yaw, -45.)
        with self.assertRaisesRegex(RuntimeError, 'failed to face'):
            AirSimAdapter._landing_reposition(a, target)
        self.assertEqual(a.target, self.pose)
        self.assertAlmostEqual(a.client.simSetCameraPose.call_args.args[1][0], -np.pi/2)
        a.client.simGetCollisionInfo.assert_not_called()

    def test_unknown_or_blocked_route_never_moves(self):
        for mode in ('route','column','depth'):
            a=self.adapter()
            if mode=='route':a.landing_planner.safe_segment=Mock(return_value=False)
            if mode=='column':a.landing_planner.world.surface[:]=np.nan;a.landing_planner.world._inflated.clear()
            if mode=='depth':a.capture.return_value=(self.pose,self.camera,self.R,np.full_like(self.depth,np.nan),1)
            with self.subTest(mode=mode),self.assertRaisesRegex(RuntimeError,'No validated'):
                a._recover_landing_footprint(self.pose,RuntimeError('uneven'),None)
            a._landing_reposition.assert_not_called()

    def test_recovery_is_bounded_and_never_descends_if_recheck_fails(self):
        a=self.adapter();a._measure_landing.side_effect=RuntimeError('new footprint still uneven')
        with self.assertRaisesRegex(RuntimeError,'hover retained'):
            a._recover_landing_footprint(self.pose,RuntimeError('uneven'),None)
        self.assertEqual(a._landing_reposition.call_count,2)
        self.assertTrue(all(call.args[0].z==self.pose.z for call in a._landing_reposition.call_args_list))

    def test_measurement_requires_consecutive_fresh_valid_frames(self):
        a=self.adapter();a._measure_landing=AirSimAdapter._measure_landing.__get__(a)
        a.client=Mock();a.airsim=Mock();a.camera_name='0';a.vehicle=''
        bad=self.depth.copy();bad[:,::2]-=1
        frames=[self.depth,self.depth,self.depth,bad,self.depth,bad,self.depth,bad,self.depth]
        a.capture.side_effect=[(self.pose,self.camera,self.R,depth,i) for i,depth in enumerate(frames)]
        with patch('coverage_mission.airsim_adapter.time.sleep'),self.assertRaisesRegex(RuntimeError,'three consecutive'):
            a._measure_landing(self.pose,.15)

    def test_landing_uses_the_scene_calibration_before_parent_district_model(self):
        a=self.adapter();a.world=demo_world('single')
        a.world.metadata.update(region='Scene3',parentRegion='District01')
        a.world.calibration_labels=np.ones_like(a.world.target,np.uint8);a.world.ground[:]=.15
        self.assertAlmostEqual(AirSimAdapter._landing_map_ground(a,self.pose),.15)

    def test_landing_does_not_accept_low_speed_at_a_displaced_turning_point(self):
        a=self.adapter();a.target=self.pose;a.hold=Mock();a.control_error=None;a.vehicle='';a.client=Mock()
        def state(x):
            return SimpleNamespace(kinematics_estimated=SimpleNamespace(
                position=SimpleNamespace(x_val=self.pose.y,y_val=x,z_val=-self.pose.z),
                linear_velocity=SimpleNamespace(x_val=0.,y_val=0.,z_val=0.)))
        a.client.getMultirotorState.side_effect=[state(self.pose.x+.4)]*6+[state(self.pose.x)]*20
        clock=[0.]
        def sleep(seconds):clock[0]+=seconds
        with patch('coverage_mission.airsim_adapter.time.monotonic',side_effect=lambda:clock[0]),patch('coverage_mission.airsim_adapter.time.sleep',side_effect=sleep):
            result=a._settle_landing_hover()
        self.assertEqual(result,self.pose);self.assertGreaterEqual(clock[0],1.6)

    def test_failure_is_saved_and_published_before_hover_wait_and_retry_can_clear_it(self):
        with tempfile.TemporaryDirectory() as tmp:
            m=Mission(demo_world('single',2));m.tick();m.finish('complete','returned_home')
            m.public_snapshot=m.public()
            pub=LivePublisher(tmp,m)
            with contextlib.redirect_stdout(io.StringIO()):
                result=record_landing_failure(m,pub,tmp,region='Scene3',task='266',budget=300,error=None,
                    landing_error='uneven_surface: 0.438 > 0.250 m',recording_errors=[],record=None)
            state=LiveReader(tmp).state()
            self.assertEqual(state['externalPhase'],'landing_failed');self.assertTrue(state['workerActive'])
            self.assertEqual(state['finalResult']['operation'],'error')
            self.assertEqual(state['metrics']['elapsed'],m.public_snapshot['metrics']['elapsed'])
            self.assertTrue((Path(tmp)/(m.id+'-result.txt')).is_file())
            saved=json.loads((Path(tmp)/(m.id+'.json')).read_text(encoding='utf-8'))
            self.assertEqual(saved['finalResult']['landingError'],result['landingError'])
            recovered=build_result(saved,landing=dict(groundContact=True,disarmed=True,apiControl=False))
            self.assertIsNone(recovered['landingError']);self.assertEqual(recovered['operation'],'completed')
            saved['landing']=dict(groundContact=True,disarmed=True,apiControl=False)
            self.assertIsNone(build_result(saved)['landingError'])
            path=pub.folder/'state.json';state=json.loads(path.read_text(encoding='utf-8'));state['updatedAt']=0
            path.write_text(json.dumps(state),encoding='utf-8')
            self.assertTrue(LiveReader(tmp).state()['workerActive'])
            state['externalPhase']='landing';path.write_text(json.dumps(state),encoding='utf-8')
            self.assertTrue(LiveReader(tmp).state()['workerActive'])


if __name__=='__main__':unittest.main()

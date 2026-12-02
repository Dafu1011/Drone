import threading
from types import SimpleNamespace as NS
import unittest
from unittest.mock import Mock,patch

from .airsim_adapter import AirSimAdapter
from .m1.camera_fov import Pose


class LandingRefinementTests(unittest.TestCase):
    def adapter(self,refined=.1,contact=True):
        a=AirSimAdapter.__new__(AirSimAdapter)
        a.control=True;a.vehicle='';a.control_error=None;a.stopped=False
        a.control_stop=threading.Event();a.control_worker=Mock()
        a.control_worker.is_alive.side_effect=lambda:not a.control_stop.is_set()
        a._on_thread=Mock();a._settle_landing_hover=Mock(return_value=Pose(12,50,20))
        a._landing_map_ground=Mock(return_value=.55)
        a._measure_landing=Mock(side_effect=[(.55,{'frames':3}),(refined,{'frames':3}),
                                           (refined,{'frames':3})])
        a.vehicle_pose=Mock(return_value=Pose(12,50,.4));a.hold=Mock()
        a.client=Mock();a.port=41451
        a.airsim=NS(LandedState=NS(Landed=0,Flying=1),MultirotorClient=Mock(return_value=a.client))
        a.client.simGetCollisionInfo.return_value=NS(time_stamp=1)
        a.client.armDisarm.return_value=True;a.client.isApiControlEnabled.return_value=False
        def state(**kwargs):
            return NS(landed_state=0 if contact and a.target.z<0 else 1,timestamp=100,
                kinematics_estimated=NS(position=NS(x_val=50,y_val=12,z_val=-.4),
                                        linear_velocity=NS(x_val=0,y_val=0,z_val=0)))
        a.client.getMultirotorState.side_effect=state
        return a

    def run_landing(self,adapter):
        clock=[0.]
        def sleep(seconds):clock[0]+=seconds
        with patch('coverage_mission.airsim_adapter.time.monotonic',side_effect=lambda:clock[0]),\
             patch('coverage_mission.airsim_adapter.time.sleep',side_effect=sleep),\
             patch('coverage_mission.flight_start.collision_confirms_ground',return_value=False):
            return adapter.land()

    def test_high_estimate_is_refined_before_confirmed_contact_and_release(self):
        a=self.adapter();result=self.run_landing(a)
        self.assertTrue(result['groundContact']);self.assertFalse(result['apiControl'])
        self.assertEqual(result['landingGround'],.1)
        self.assertEqual(a._measure_landing.call_count,2)
        self.assertEqual(result['diagnostics'][0]['reason'],'near_ground_remeasurement')
        a.client.armDisarm.assert_called_once_with(False,vehicle_name='')
        a.client.enableApiControl.assert_called_once_with(False,vehicle_name='')

    def test_large_or_invalid_refinement_retains_control(self):
        for ground in (-1.,float('nan')):
            a=self.adapter(refined=ground)
            with self.subTest(ground=ground),self.assertRaisesRegex(RuntimeError,'disagrees'):
                self.run_landing(a)
            a.client.armDisarm.assert_not_called();a.client.enableApiControl.assert_not_called()

    def test_remeasurements_are_bounded_and_low_speed_alone_never_disarms(self):
        a=self.adapter(contact=False)
        with self.assertRaisesRegex(RuntimeError,'Ground contact was not confirmed'):self.run_landing(a)
        self.assertEqual(a._measure_landing.call_count,3)
        a.client.armDisarm.assert_not_called();a.client.enableApiControl.assert_not_called()

    def test_nonresponsive_descent_reports_measured_stall_or_stale_state_and_holds(self):
        for fresh in (True,False):
            with self.subTest(fresh=fresh):
                a=self.adapter(contact=False)
                read=a.client.getMultirotorState.side_effect
                frames=[]
                def stationary(**kwargs):
                    state=read(**kwargs)
                    state.kinematics_estimated.position.z_val=-30.068
                    state.timestamp=100+len(frames) if fresh else 100
                    frames.append(state.timestamp)
                    return state
                a.client.getMultirotorState.side_effect=stationary
                a.vehicle_pose.return_value=Pose(12,50,30.068)
                reason='descent_stalled' if fresh else 'descent_telemetry_stale'
                with self.assertRaisesRegex(RuntimeError,reason):
                    self.run_landing(a)
                event=a.landing_diagnostics[-1]
                self.assertEqual(event['reason'],reason)
                self.assertTrue(8.<=event['elapsed']<8.2)
                self.assertEqual(event['drop'],0.)
                self.assertEqual(event['altitude'],30.068)
                self.assertEqual(a.target,a.vehicle_pose.return_value)
                self.assertTrue(a.control)
                a.client.armDisarm.assert_not_called()
                a.client.enableApiControl.assert_not_called()

    def test_continuing_descent_resets_progress_window_before_touchdown(self):
        a=self.adapter(contact=True)
        read=a.client.getMultirotorState.side_effect
        frames=[]
        def descending(**kwargs):
            state=read(**kwargs)
            state.kinematics_estimated.position.z_val=-max(.4,6.-len(frames)*.05)
            state.timestamp+=len(frames)
            frames.append(state.timestamp)
            return state
        a.client.getMultirotorState.side_effect=descending
        self.assertFalse(self.run_landing(a)['apiControl'])
        self.assertGreater(len(frames),100)

    def test_release_must_be_confirmed_before_reporting_shutdown_complete(self):
        a=self.adapter();a.client.isApiControlEnabled.return_value=True
        with self.assertRaisesRegex(RuntimeError,'release was not confirmed'):self.run_landing(a)
        self.assertTrue(a.control);self.assertFalse(a.stopped)

    def test_confirmed_contact_stops_setpoints_before_disarm_and_retry_skips_descent(self):
        a=self.adapter()
        a.control_worker.is_alive.side_effect=None
        a.control_worker.is_alive.return_value=True
        with self.assertRaisesRegex(RuntimeError,'worker has not stopped'):
            self.run_landing(a)
        self.assertTrue(a.landing_cleanup_pending)
        self.assertTrue(a.control_stop.is_set())
        a.client.armDisarm.assert_not_called()
        a.client.enableApiControl.assert_not_called()
        a.control_worker.is_alive.return_value=False
        result=self.run_landing(a)
        self.assertFalse(a.landing_cleanup_pending)
        a._settle_landing_hover.assert_called_once()
        self.assertIs(self.run_landing(a),result)
        self.assertLessEqual(len(result['descent']),24)
        self.assertIn('positionENU',result['descent'][0])

    def test_lost_release_readback_reconciles_without_new_motion_or_disarm(self):
        a=self.adapter()
        a.client.isApiControlEnabled.side_effect=[TimeoutError('reply lost'),False]
        with self.assertRaisesRegex(TimeoutError,'reply lost'):
            self.run_landing(a)
        self.assertTrue(a.control_stop.is_set())
        self.assertTrue(a.control)
        self.assertTrue(a.landing_cleanup_pending)
        with patch('coverage_mission.airsim_adapter.threading.Thread') as worker:
            self.assertFalse(self.run_landing(a)['apiControl'])
            worker.assert_not_called()
        a._settle_landing_hover.assert_called_once()
        a.client.armDisarm.assert_called_once_with(False,vehicle_name='')
        a.client.enableApiControl.assert_called_once_with(False,vehicle_name='')

    def test_release_command_timeout_with_confirmed_disabled_state_completes_cleanup(self):
        a=self.adapter()
        a.client.enableApiControl.side_effect=TimeoutError('reply lost')
        self.assertFalse(self.run_landing(a)['apiControl'])
        self.assertFalse(a.control)

    def test_missing_release_readback_does_not_report_a_released_lease(self):
        a=self.adapter()
        a.client.isApiControlEnabled.side_effect=[None,False]
        with self.assertRaisesRegex(RuntimeError,'readback'):
            self.run_landing(a)
        self.assertTrue(a.control)
        self.assertTrue(a.landing_cleanup_pending)
        self.assertFalse(self.run_landing(a)['apiControl'])
        a.client.enableApiControl.assert_called_once()


if __name__=='__main__':unittest.main()

import unittest
from types import SimpleNamespace as NS
from unittest.mock import Mock

import numpy as np
from scipy.spatial.transform import Rotation

from .airsim_adapter import AirSimAdapter, HeadingTimeout
from .exploration_live import ExplorationSession
from .m1.camera_fov import Pose
from .world import demo_world


class HeadingTests(unittest.TestCase):
    def test_capture_preserves_image_azimuth_at_nadir_and_optical_yaw_elsewhere(self):
        adapter = AirSimAdapter.__new__(AirSimAdapter)
        adapter._on_thread = Mock()
        adapter.client = Mock()
        adapter.airsim = Mock()
        adapter.vehicle, adapter.camera_name = '', '0'
        adapter.client.simGetCameraInfo.return_value = NS(fov=90.)
        rgb = NS(width=4, height=4, time_stamp=42, image_data_uint8=b'')
        for yaw, pitch, roll in ((270, -90, 0), (35, -89.999, 0), (120, -45, 20)):
            with self.subTest(yaw=yaw, pitch=pitch):
                q = Rotation.from_euler('ZYX', [yaw, pitch, roll], degrees=True).as_quat()
                depth = NS(width=4, height=4, time_stamp=42, image_data_float=np.ones(16),
                           camera_position=NS(x_val=0, y_val=0, z_val=-20),
                           camera_orientation=NS(**dict(zip(('x_val','y_val','z_val','w_val'), q))))
                adapter.client.simGetImages.return_value = rgb, depth
                pose, _, rotation, _, _ = adapter.capture()
                self.assertAlmostEqual((pose.yaw-yaw+180)%360-180, 0)
                self.assertAlmostEqual(pose.pitch, pitch, places=4)
                np.testing.assert_allclose(rotation@rotation.T, np.eye(3), atol=1e-12)

    def setUp(self):
        self.now = 0.
        self.session = ExplorationSession(demo_world(), clock=lambda: self.now)
        self.session._phase = 'running'
        self.session._options.update(executionMode='saved-route', speed=2., budget=300.)
        self.session._adapter = Mock()
        self.session._body = self.session._camera_pose = Pose(10., 10., 20., 0., -60.)
        self.session._adapter.vehicle_pose.return_value = self.session._body
        self.session._planner = Mock()
        self.session._planner.safe_segment.return_value = True
        self.session._return_cost = Mock(return_value=0.)
        self.session._capture = Mock(return_value=True)

    def test_partial_turn_yields_to_command_loop_and_stall_remains_an_error(self):
        target = Pose(10., 10., 20., 90., -60.)
        move = self.session._adapter.move
        move.side_effect = HeadingTimeout(60., 30.)
        self.session._step_to(target)
        self.assertEqual(move.call_args.args[2], 2.)
        self.session._capture.assert_called_once()
        move.side_effect = HeadingTimeout(60., 0.)
        with self.assertRaises(HeadingTimeout):
            self.session._step_to(target)

    def test_return_translation_preserves_body_heading(self):
        destination = Pose(6., 10., 20., 270., -60.)
        adapter = self.session._adapter
        adapter.vehicle_pose.side_effect = [self.session._body, Pose(8., 10., 20., 12., -60.)]
        adapter.move.side_effect = HeadingTimeout(0., 12.)
        self.session._step_to(destination, returning=True)
        requested, _, timeout = self.session._adapter.move.call_args.args
        self.assertEqual(requested.yaw, self.session._body.yaw)
        self.assertLess(requested.x, self.session._body.x)
        self.assertEqual(timeout, 2.)
        adapter.vehicle_pose.side_effect = [self.session._body, self.session._body]
        with self.assertRaises(HeadingTimeout):
            self.session._step_to(destination, returning=True)

    def test_optical_heading_mismatch_cannot_complete_a_frame(self):
        self.session._frames = [dict(kind='observe', pose=self.session._body, dwell=0.)]
        self.session._camera_pose = Pose(10., 10., 20., 90., -60.)
        self.session._step_to = Mock()
        self.session._flight_tick()
        self.now = 6.1
        with self.assertRaisesRegex(RuntimeError, 'orientation stalled'):
            self.session._flight_tick()
        self.assertEqual(self.session._frame_index, 0)

    def test_successful_no_op_moves_cannot_stall_survey_or_return(self):
        destination = Pose(18., 10., 20., 0., -60.)
        for returning in (False, True):
            with self.subTest(returning=returning):
                self.session._step_to(destination, returning)
                self.now += 4.
                self.session._step_to(destination, returning)
                self.now += 2.1
                with self.assertRaisesRegex(RuntimeError, 'translation stalled'):
                    self.session._step_to(destination, returning)

    def test_translation_timer_restarts_after_progress_pause_or_new_plan(self):
        destination = Pose(18., 10., 20., 0., -60.)
        self.session._step_to(destination)
        self.now = 5.
        self.session._adapter.vehicle_pose.return_value = Pose(10.2, 10., 20., 0., -60.)
        self.session._step_to(destination)
        self.now = 9.
        self.session._step_to(destination)
        self.session._command('pause', {})
        self.now = 20.
        self.session._command('resume', {})
        self.session._step_to(destination)
        self.session._generation += 1
        self.now = 27.
        self.session._step_to(destination)
        self.now = 34.
        self.session._step_to(Pose(10.3, 10., 20., 170., -60.))

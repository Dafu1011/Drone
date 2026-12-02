import signal
from pathlib import Path
import unittest
from unittest.mock import Mock,patch

from .shutdown_signals import ShutdownSignals
from . import search_cli
from .world import demo_world
from .m1.camera_fov import Pose


class ShutdownSignalTests(unittest.TestCase):
    def test_first_interrupt_stops_work_and_later_interrupts_protect_cleanup(self):
        previous=signal.getsignal(signal.SIGINT)
        with ShutdownSignals() as shutdown:
            with self.assertRaises(KeyboardInterrupt):signal.raise_signal(signal.SIGINT)
            self.assertTrue(shutdown.requested);self.assertEqual(shutdown.phase,'cleanup')
            signal.raise_signal(signal.SIGINT)
            shutdown.retry_wait()
            with self.assertRaises(KeyboardInterrupt):signal.raise_signal(signal.SIGINT)
            self.assertEqual(shutdown.phase,'cleanup')
            signal.raise_signal(signal.SIGINT)
        self.assertEqual(signal.getsignal(signal.SIGINT),previous)

    def test_normal_completion_cleanup_is_also_protected_and_handler_restored_on_error(self):
        previous=signal.getsignal(signal.SIGINT)
        with self.assertRaisesRegex(RuntimeError,'fixture'):
            with ShutdownSignals() as shutdown:
                shutdown.cleanup();signal.raise_signal(signal.SIGINT)
                raise RuntimeError('fixture')
        self.assertEqual(signal.getsignal(signal.SIGINT),previous)

    def exercise_cli(self,stage='search',recording_failure=False,retry=False):
        events=[];adapter=Mock(control=True)
        adapter.vehicle_pose.return_value=Pose(12,50,20)
        mission=Mock(status='running');mission.save.return_value=Path('fixture.json')
        mission.world=demo_world()
        mission.public.return_value=dict(id='fixture',status='stopped',metrics=dict(elapsed=1,budget=300),
            search=dict(outcome='inconclusive',reason='user_stop',stoppedAt=1))
        def interrupt(*args,**kwargs):
            events.append('stop');signal.raise_signal(signal.SIGINT)
        if stage=='startup':adapter.start_control.side_effect=interrupt
        else:mission.tick.side_effect=interrupt
        def finish(*args):
            events.append('finish');signal.raise_signal(signal.SIGINT)
        mission.finish.side_effect=finish
        def close():
            events.append('close');signal.raise_signal(signal.SIGINT)
        adapter.close.side_effect=close
        def save(*args):
            events.append('save');signal.raise_signal(signal.SIGINT)
            if recording_failure:raise OSError('disk full')
            return Path('fixture.json')
        mission.save.side_effect=save
        def land(**kwargs):
            events.append('land');signal.raise_signal(signal.SIGINT)
            if retry and events.count('land')==1:raise RuntimeError('ground not confirmed')
            events.extend(['disarm','release']);adapter.control=False
            return dict(groundContact=True,disarmed=True,apiControl=False)
        adapter.land.side_effect=land
        def retry_wait(**kwargs):
            self.assertTrue(adapter.control);events.append('retry');signal.raise_signal(signal.SIGINT)
        adapter.control_worker.join.side_effect=retry_wait
        previous=signal.getsignal(signal.SIGINT)
        with patch.object(search_cli,'DistrictAtlas'),patch.object(search_cli,'scene_world',return_value=demo_world()),\
             patch.object(search_cli,'load_task',return_value={'id':'1','region':'Scene1'}),\
             patch.object(search_cli,'LocalVisualDetector'),\
             patch('coverage_mission.airsim_adapter.AirSimAdapter',return_value=adapter),\
             patch.object(search_cli,'SearchMission',return_value=mission),patch.object(search_cli,'LivePublisher'),\
             patch.object(search_cli,'record_landing_failure') as failure,\
             patch.object(search_cli,'save_result',return_value=(Path('result.json'),Path('result.txt'))) as result,\
             patch('builtins.print'):
            with self.assertRaises(SystemExit):search_cli.main(['1','--mode','fly','--start','current'])
        self.assertFalse(adapter.control);self.assertEqual(events.count('release'),1)
        self.assertLess(events.index('stop'),events.index('land'))
        self.assertEqual(result.call_args.args[0]['landing']['apiControl'],False)
        self.assertEqual(signal.getsignal(signal.SIGINT),previous)
        if retry:self.assertEqual(adapter.land.call_count,2);failure.assert_called_once()
        else:adapter.land.assert_called_once()
        return events

    def test_ctrl_c_during_search_releases_after_landing_despite_repeated_keypresses(self):
        self.exercise_cli()

    def test_ctrl_c_during_takeoff_still_lands_and_releases(self):
        self.exercise_cli(stage='startup')

    def test_recording_failure_and_repeated_ctrl_c_do_not_skip_landing(self):
        self.exercise_cli(recording_failure=True)

    def test_failed_landing_retains_control_until_ctrl_c_retry_succeeds(self):
        self.exercise_cli(retry=True)


if __name__=='__main__':unittest.main()

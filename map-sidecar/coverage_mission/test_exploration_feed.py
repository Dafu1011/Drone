import copy
import json
from pathlib import Path
from tempfile import TemporaryDirectory
import unittest

import numpy as np

from .exploration_feed import ExplorationPublisher
from .live_feed import LiveReader, atomic
from .world import World


def fixture():
    world = World([0., 0., 2., .5], .5, np.array([[0., 0., np.nan, 5.]]),
                  np.array([[0., 0., np.nan, 0.]]), np.array([[True, True, True, False]]),
                  'Scene3', metadata=dict(source='atlas', region='Scene3'))
    pose = dict(x=.25, y=.25, z=20., yaw=90., pitch=-45.)
    route = dict(points=[dict(x=.25, y=.25, z=20.), dict(x=1.75, y=.25, z=20.)], visibleCells=[0, 1, 2])
    snapshot = dict(sessionId='session-1', runId='run-1', scene='Scene3', status='running',
                    executionMode='saved-route', flightActive=True, elapsed=1., budget=120.,
                    vehiclePose=pose, cameraPose=pose, settings=dict(speed=2., clearance=3., maxAltitude=60.),
                    trail=[dict(position=[.25, .25, 20.], elapsed=1., yaw=90.)],
                    plan=dict(route=route), routeExecution=dict(sourceId='saved-1', sourceHash='abc123',
                    sourcePoints=copy.deepcopy(route['points']), completedFrames=1, totalFrames=2),
                    evidence=dict(grid=dict(bounds=list(world.bounds), resolution=.5, width=4, height=1),
                        states=[2, 3, 4, 6], seenCells=[0], visibleCells=[0], blockedCells=[1],
                        unknownCells=[2], blueCells=[3], stamp=100, cameraPose=pose, vehiclePose=pose,
                        metrics=dict(coveredArea=.25, targetArea=.75, remainingArea=.5, coverage=1/3,
                                     frames=1, knownGroundArea=.5)))
    return world, snapshot


class ExplorationFeedTests(unittest.TestCase):
    def test_native_evidence_reaches_legacy_reader_without_predicted_green(self):
        world, snapshot = fixture()
        before = copy.deepcopy(snapshot)
        with TemporaryDirectory() as folder:
            publisher = ExplorationPublisher(folder, world)
            self.assertTrue(publisher.publish(snapshot, b'png', force=True))
            data = LiveReader(folder).state(True)
            self.assertEqual(data['id'], 'exploration-run-1')
            self.assertEqual(data['world']['width'], 4)
            self.assertEqual(data['world']['resolution'], .5)
            self.assertEqual(data['states'], [2, 3, 4, 6])
            self.assertEqual(data['metrics']['coveredArea'], .25)
            self.assertEqual(data['metrics']['targetArea'], .75)
            self.assertAlmostEqual(data['metrics']['coverage'], 1/3)
            self.assertEqual(data['currentOccluded'], [1])
            self.assertEqual(data['plan'], [[.25, .25, 20.], [1.75, .25, 20.]])
            self.assertEqual(data['referencePlan'], data['plan'])
            self.assertEqual(data['predictionExecution']['sourceHash'], 'abc123')
            self.assertNotIn('search', data)
            self.assertTrue(data['workerActive'])
            self.assertEqual(LiveReader(folder).camera(), b'png')
        self.assertEqual(snapshot, before)

    def test_later_occlusion_keeps_green_and_replay_deltas_exclude_future_predictions(self):
        world, snapshot = fixture()
        with TemporaryDirectory() as folder:
            publisher = ExplorationPublisher(folder, world)
            publisher.publish(snapshot, b'mission-image', force=True)
            snapshot.update(elapsed=2., status='complete', flightActive=False,
                            landing=dict(groundContact=True, disarmed=True, apiControl=False))
            snapshot['trail'].append(dict(position=[1.25, .25, 20.], elapsed=2., yaw=90.))
            snapshot['routeExecution']['completedFrames'] = 2
            snapshot['evidence'].update(stamp=200, states=[2, 2, 4, 6], seenCells=[0, 1], visibleCells=[1], blockedCells=[0])
            snapshot['evidence']['metrics'].update(coveredArea=.5, remainingArea=.25, frames=2)
            publisher.finish(snapshot, b'landing-image')
            reader = LiveReader(folder)
            state = reader.state()
            self.assertFalse(state['workerActive'])
            self.assertEqual(state['states'][0], 2)
            self.assertEqual(state['currentOccluded'], [0])
            self.assertEqual(state['metrics']['pathLength'], 1.)
            self.assertEqual(reader.camera(), b'mission-image')
            replay = json.loads(reader.replay())
            self.assertEqual([e['new'] for e in replay['events']], [[0], [1]])
            self.assertEqual([e['blue'] for e in replay['events']], [[3], [3]])
            self.assertEqual([e['executedFrames'] for e in replay['events']], [1, 2])
            self.assertEqual(replay['metrics']['coveredArea'], .5)
            self.assertTrue(replay['landing']['disarmed'])

    def test_readonly_observer_and_other_active_task_are_not_replaced(self):
        world, snapshot = fixture()
        with TemporaryDirectory() as folder:
            publisher = ExplorationPublisher(folder, world)
            self.assertFalse(publisher.publish(dict(snapshot, runId=None), force=True))
            self.assertFalse((Path(folder)/'coverage_runs/cli-live/latest.json').exists())
            owner = ExplorationPublisher(folder, world)
            owner.publish(dict(snapshot, runId='other-run'), force=True)
            pointer = (Path(folder)/'coverage_runs/cli-live/latest.json').read_bytes()
            self.assertFalse(publisher.publish(snapshot, force=True))
            self.assertEqual((Path(folder)/'coverage_runs/cli-live/latest.json').read_bytes(), pointer)
            self.assertIn('Another active task', publisher.warning)

    def test_new_run_starts_a_separate_native_evidence_history(self):
        world, snapshot = fixture()
        with TemporaryDirectory() as folder:
            publisher = ExplorationPublisher(folder, world)
            publisher.finish(dict(snapshot, status='complete', flightActive=False))
            old = (Path(folder)/'coverage_runs/cli-live/exploration-run-1/replay.json').read_bytes()
            next_run = copy.deepcopy(snapshot)
            next_run['runId'] = 'run-2'
            next_run['evidence'].update(states=[1, 2, 4, 6], seenCells=[1], visibleCells=[1], blockedCells=[])
            self.assertTrue(publisher.publish(next_run, force=True))
            self.assertEqual(publisher.events[0]['new'], [1])
            self.assertEqual((Path(folder)/'coverage_runs/cli-live/exploration-run-1/replay.json').read_bytes(), old)
            self.assertEqual(LiveReader(folder).state()['states'], [1, 2, 4, 6])

    def test_misaligned_or_unmeasured_green_cannot_be_published(self):
        world, snapshot = fixture()
        with TemporaryDirectory() as folder:
            for mutate in ('grid', 'green', 'area'):
                bad = copy.deepcopy(snapshot)
                if mutate == 'grid':
                    bad['evidence']['grid']['resolution'] = 1.
                elif mutate == 'green':
                    bad['evidence']['states'][1] = 2
                else:
                    bad['evidence']['metrics']['coveredArea'] = 50.
                with self.subTest(mutate=mutate), self.assertRaises(ValueError):
                    ExplorationPublisher(folder, world).publish(bad, force=True)
            self.assertFalse((Path(folder)/'coverage_runs/cli-live/latest.json').exists())

    def test_quality_overlay_survives_sync_and_replay_without_adding_green(self):
        world, snapshot = fixture()
        snapshot['evidence'].update(states=[2, 1, 4, 6], visibleCells=[], blockedCells=[],
            qualityLimitedCells=[0, 1], qualityThresholds=dict(maxGsdMetersPerPixel=.6),
            qualityMeaning='Supported depth with failed geometric image-quality threshold')
        with TemporaryDirectory() as folder:
            publisher = ExplorationPublisher(folder, world)
            snapshot.update(status='complete', flightActive=False)
            self.assertTrue(publisher.finish(snapshot))
            reader = LiveReader(folder)
            data = reader.state()
            self.assertEqual(data['qualityLimitedCells'], [0, 1])
            self.assertEqual(data['qualityThresholds']['maxGsdMetersPerPixel'], .6)
            self.assertEqual(data['states'], [2, 1, 4, 6])
            self.assertEqual(data['metrics']['coveredArea'], .25)
            replay = json.loads(reader.replay())
            self.assertEqual(replay['events'][0]['qualityLimited'], [0, 1])
            self.assertEqual(replay['events'][0]['new'], [0])

    def test_unknown_blocked_or_current_visible_cannot_be_relabelled_quality_limited(self):
        world, snapshot = fixture()
        with TemporaryDirectory() as folder:
            for cell in range(4):
                bad = copy.deepcopy(snapshot)
                bad['evidence']['qualityLimitedCells'] = [cell]
                with self.subTest(cell=cell), self.assertRaises(ValueError):
                    ExplorationPublisher(folder, world).publish(bad, force=True)


if __name__ == '__main__':
    unittest.main()

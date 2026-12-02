import json
from pathlib import Path
import tempfile
import unittest
from unittest.mock import patch

import numpy as np

from . import probe_visibility_audit as audit
from .scene_ground_review import file_hash
from .world import World


class ProbeVisibilityAuditTests(unittest.TestCase):
    def setUp(self):
        temp = tempfile.TemporaryDirectory()
        self.addCleanup(temp.cleanup)
        self.root = Path(temp.name)
        self.probes = self.root / 'probes'
        self.probes.mkdir()
        self.release_dir = self.root / 'data' / 'scene-ground-review'
        self.release_dir.mkdir(parents=True)
        grid = np.zeros((2, 4))
        self.world = World([0., 0., 2., 1.], .5, grid.copy(), grid.copy(), np.ones_like(grid, bool),
                           metadata=dict(region='Scene1', atlasVersion='atlas', groundMaskRevision='rev', fingerprint='map'))
        self.world.known[0, 3] = False
        stations = [[[.25, .25, 2.]], [[.25, .25, 2.], [1.75, .25, 2.]]]
        self.meta = dict(scene='Scene1', resolution=.5, bounds=self.world.bounds, shape=[2, 4], fingerprint='map',
                         groups=stations, frames=[
                             dict(split=0, station=0, stamp=10, validCells=1, cameraNED=[.25, .25, -2.]),
                             dict(split=1, station=0, stamp=11, validCells=5, cameraNED=[.25, .25, -2.]),
                             dict(split=1, station=1, stamp=12, validCells=2, cameraNED=[.25, 1.75, -2.])])
        self.arrays = dict(ids0=np.array([6]), z0=np.zeros(1),
                           ids1=np.array([0, 1, 2, 3, 5, 0, 4]), z1=np.array([0., 0., .25, 0., .26, 0., 0.]))
        self.publish()

    def publish(self):
        np.savez(self.probes / 'Scene1.npz', **self.arrays)
        (self.probes / 'Scene1.json').write_text(json.dumps(self.meta), 'utf8')
        entry = dict(sources=dict(exterior='probes', exteriorSha256=file_hash(self.probes / 'Scene1.npz')),
                     review=dict(exteriorFrames=3))
        release = dict(atlas='atlas', version='rev', fingerprint='map', rowOrder='south-to-north',
                       scenes={'Scene1': entry})
        (self.release_dir / 'current.json').write_text(json.dumps(release), 'utf8')

    def test_positive_origins_and_native_area(self):
        def replay(reviewed, origin, targets):
            ix, iy = self.world.index(targets).T
            ids = ix + iy * 4
            self.assertEqual(origin[2], 2.)
            self.assertEqual(origin[1], .25)
            if reviewed:
                return np.isin(ids, [0, 1, 2]), ids == 1
            # Cell 1 is visible at this station, but has no positive return there.
            return np.full(len(ids), origin[0] == 1.75), np.zeros(len(ids), bool)

        with patch.object(audit, '_ray_world', side_effect=lambda world, reviewed_ground=False: reviewed_ground), \
                patch.object(audit, 'optical_ground_los', side_effect=replay):
            report = audit.audit_probe_visibility(self.root, 'Scene1', self.world)
        self.assertEqual(report['holdoutFrames'], 2)
        self.assertEqual(report['positiveFrameCellPairs'], 5)
        self.assertEqual(report['groundReturnArea'], 1.)
        self.assertEqual(report['baselineReproducedArea'], .5)
        self.assertEqual(report['reviewedReproducedArea'], .5)
        self.assertEqual(report['gainedArea'], .25)
        self.assertEqual(report['lostArea'], .25)
        self.assertEqual(report['actualObservedArea'], 0)

    def test_hash_frame_slices_and_bounds(self):
        with (self.probes / 'Scene1.npz').open('ab') as stream:
            stream.write(b'wrong')
        with self.assertRaisesRegex(ValueError, 'checksum'):
            audit.audit_probe_visibility(self.root, 'Scene1', self.world)
        self.arrays['ids1'][-1] = 8
        self.publish()
        with self.assertRaisesRegex(ValueError, 'depth arrays'):
            audit.audit_probe_visibility(self.root, 'Scene1', self.world)
        self.arrays['ids1'][-1] = 4
        self.meta['frames'][-1]['validCells'] = 1
        self.publish()
        with self.assertRaisesRegex(ValueError, 'exhaust'):
            audit.audit_probe_visibility(self.root, 'Scene1', self.world)

    def test_registration_time_and_camera_origin(self):
        self.meta['frames'][-1]['stamp'] = 11
        self.publish()
        with self.assertRaisesRegex(ValueError, 'frame time'):
            audit.audit_probe_visibility(self.root, 'Scene1', self.world)
        self.meta['frames'][-1]['stamp'] = 12
        self.meta['frames'][0]['cameraNED'][2] = 0.
        self.publish()
        with self.assertRaisesRegex(ValueError, 'registered station'):
            audit.audit_probe_visibility(self.root, 'Scene1', self.world)
        self.meta['fingerprint'] = 'different'
        self.publish()
        with self.assertRaisesRegex(ValueError, 'registration'):
            audit.audit_probe_visibility(self.root, 'Scene1', self.world)


if __name__ == '__main__':
    unittest.main()

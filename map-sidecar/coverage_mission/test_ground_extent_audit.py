import json
from pathlib import Path
import tempfile
import unittest

import numpy as np

from .ground_extent_audit import DEPTH_GROUPS, audit_ground_extent
from .scene_ground_review import REASONS, file_hash


class GroundExtentAuditTests(unittest.TestCase):
    def setUp(self):
        temp = tempfile.TemporaryDirectory()
        self.addCleanup(temp.cleanup)
        self.root = Path(temp.name)
        self.base = self.root / 'data' / 'scene-ground-review'
        (self.base / 'v1').mkdir(parents=True)
        atlas = dict(version='atlas', fingerprint='world', coordinateSystem='ENU_METERS')
        (self.root / 'data' / 'atlas-current.json').write_text(json.dumps(atlas), 'utf8')
        self.path = self.base / 'v1' / 'Scene1.npz'
        self.bounds = [-7., -4., -5., -2.5]
        self.labels = np.array([[0, 0, 1, 2], [0, 1, 0, 1], [1, 1, 1, 0]], np.uint8)
        self.previous = self.labels.copy()
        self.previous[0, 2] = 0
        self.verdict = np.array([[5, 6, 2, 1], [6, 0, 7, 0], [0, 0, 0, 5]], np.uint8)
        self.errors = np.full((3, 4), np.nan)
        self.errors[0, 2] = .125
        self.map_dir = self.root / 'coverage_runs' / 'scene-maps' / 'Scene1'
        self.map_dir.mkdir(parents=True)
        self.manifest = dict(scene='Scene1', width=4, height=3, resolution=.5, bounds=self.bounds,
                             coordinateSystem='ENU_METERS', numericRowOrder='south-to-north',
                             sourceMetadata=dict(fingerprint='world', atlasVersion='atlas', groundMaskRevision='v1'))
        (self.map_dir / 'manifest.json').write_text(json.dumps(self.manifest), 'utf8')
        reasons = dict(zip(REASONS, [1.25, .25, .25, 0., 0., .5, .5, .25, 0.]))
        self.review = dict(previousPendingArea=1.5, testedArea=1.5, newlyVerifiedGroundArea=.25,
                           remainingPendingArea=1.25, knownGroundArea=1.5, candidateArea=2.75,
                           reasonArea=reasons, resolution=.5, heldoutP95Meters=.125)
        self.save()

    def save(self, **extra):
        np.savez(self.path, labels=self.labels, previousLabels=self.previous, verdict=self.verdict,
                 holdoutError=self.errors, bounds=self.bounds, signature='source', **extra)
        entry = dict(review=self.review, sha256=file_hash(self.path), baseSignature='source')
        release = dict(atlas='atlas', version='v1', fingerprint='world', scenes={'Scene1': entry},
                       rowOrder='south-to-north', reasonCodes=dict(enumerate(REASONS)))
        (self.base / 'current.json').write_text(json.dumps(release), 'utf8')

    def test_full_grid_diagonals_bounds_and_causes(self):
        result = audit_ground_extent(self.root, 'Scene1', .75)
        self.assertEqual(result['remainingPendingCount'], 3)
        self.assertEqual(result['candidateArea'], 2.75)
        self.assertEqual(result['remainingPendingArea'], 1.25)
        self.assertEqual(result['largePendingPatches'], [
            dict(area=.75, boundsENU=[-7., -4., -6., -3.], reasonArea={REASONS[5]: .25, REASONS[6]: .5})])
        self.assertEqual(result['largestPendingPatch'], result['largePendingPatches'][0])
        self.assertEqual(result['pendingReasonArea'], {REASONS[5]: .5, REASONS[6]: .5, REASONS[7]: .25})
        self.assertFalse(result['missionCoverageCredited'])
        self.assertEqual(audit_ground_extent(self.root, 'Scene1')['largePendingPatches'], [])

    def test_zero_pending(self):
        self.labels[:] = self.previous[:] = 1
        self.verdict[:] = 0
        self.errors[:] = np.nan
        self.review.update(previousPendingArea=0., testedArea=0., newlyVerifiedGroundArea=0.,
                           remainingPendingArea=0., knownGroundArea=3., candidateArea=3., heldoutP95Meters=None,
                           reasonArea={key: 3. if key == REASONS[0] else 0. for key in REASONS})
        self.save()
        result = audit_ground_extent(self.root, 'Scene1')
        self.assertEqual(result['remainingPendingCount'], 0)
        self.assertIsNone(result['largestPendingPatch'])
        self.assertEqual(result['largePendingArea'], 0)

    def test_reports_observation_groups_and_checks_the_downloaded_cells(self):
        ground = np.zeros(self.labels.shape)
        groups = {key:np.full(self.labels.shape, np.nan) for key in DEPTH_GROUPS}
        groups['overheadFit'][0,1] = 5.
        groups['exteriorFit'][1,0] = groups['exteriorHoldout'][1,0] = 3.
        self.save(ground=ground, **groups)
        self.manifest.update(numericFile='maps.npz', rasters={'G':{'numericKey':'GConfirmed'}})
        (self.map_dir / 'manifest.json').write_text(json.dumps(self.manifest), 'utf8')
        data = dict(resolution=.5, bounds=self.bounds, rowOrder='south-to-north',
                    G=ground, GConfirmed=np.where(self.labels == 1, ground, np.nan),
                    GReview=self.verdict.copy(), GDomain=np.choose(self.labels, [2, 1, 3]),
                    groundKnown=self.labels != 0, target=self.labels != 2)
        path = self.map_dir / 'maps.npz'
        np.savez(path, **data)
        result = audit_ground_extent(self.root, 'Scene1')
        self.assertTrue(result['publishedGroundMatchesReview'])
        groups = result['pendingDepthGroups']['areaM2ByNumberOfFiniteGroups']
        self.assertEqual(groups['6'], [0., .25, .25, 0., 0.])
        self.assertEqual(groups['7'], [.25, 0., 0., 0., 0.])
        data['GConfirmed'][0,1] = 5.
        np.savez(path, **data)
        with self.assertRaisesRegex(ValueError, 'confirmed ground elevation'):
            audit_ground_extent(self.root, 'Scene1')
        data['GConfirmed'][0,1] = np.nan
        data['GReview'][0,0], data['GReview'][0,1] = 6, 5  # Same totals, different cells.
        np.savez(path, **data)
        with self.assertRaisesRegex(ValueError, 'reviewed ground grid'):
            audit_ground_extent(self.root, 'Scene1')

    def test_checksum_and_spatial_registration(self):
        with self.path.open('ab') as stream:
            stream.write(b'changed')
        with self.assertRaisesRegex(ValueError, 'checksum'):
            audit_ground_extent(self.root, 'Scene1')
        self.save()
        self.manifest['numericRowOrder'] = 'north-to-south'
        (self.map_dir / 'manifest.json').write_text(json.dumps(self.manifest), 'utf8')
        with self.assertRaisesRegex(ValueError, 'registration'):
            audit_ground_extent(self.root, 'Scene1')

    def test_mismatched_accounting_does_not_pass(self):
        self.review['candidateArea'] = self.review['knownGroundArea']
        self.save()
        with self.assertRaisesRegex(ValueError, 'ground areas'):
            audit_ground_extent(self.root, 'Scene1')
        self.verdict[0, 0] = 0
        self.save()
        with self.assertRaisesRegex(ValueError, 'verdicts'):
            audit_ground_extent(self.root, 'Scene1')


if __name__ == '__main__':
    unittest.main()

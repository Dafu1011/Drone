import hashlib
import json
from pathlib import Path
import tempfile
import unittest
from unittest.mock import patch

import numpy as np

from .exploration_history_audit import RECORDED_BUDGET_POLICY, audit_archive, build_exploration_history_audit
from .prediction_server import geometry_fingerprint
from .world import World


class ExplorationHistoryAuditTests(unittest.TestCase):
    def setUp(self):
        tmp = tempfile.TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        self.root = Path(tmp.name) / 'exploration'
        self.root.mkdir()
        # Cells 3 and 8 are excluded. Blue overlays both candidate cell 6 and
        # excluded cell 8; their shared display code cannot identify the domain.
        self.target = np.array([[1, 1, 1], [0, 1, 1], [1, 1, 0]], bool)
        z = np.zeros_like(self.target, float)
        self.world = World([0., 0., 3., 3.], 1., z, z, self.target)

    def sample(self):
        return dict(scene='Scene1', mode='exploration', status='error', reason='reset', stopReason='user-stop',
                    startup=dict(autoTakeoff=True, startENU=[1, 1, 0], readyENU=[1, 1, 30]),
                    trail=[dict(position=[1, 1, 30])], metrics=dict(frames=5, targetArea=7.,
                    coveredArea=2., coverage=2/7, coverageDomain='depth_confirmed_native_target_ground'),
                    evidence=dict(grid=dict(width=3, height=3, bounds=[0., 0., 3., 3.], resolution=1.,
                    nativeStride=1, rowOrder='south-to-north'), states=[1, 2, 1, 0, 2, 3, 6, 1, 6],
                    seenCells=[1, 4], visibleCells=[1, 4], blockedCells=[5], unknownCells=[6],
                    outOfViewCells=[0, 2, 7]))

    def write(self, record, run='run'):
        record['runId'] = run
        path = self.root / 'session' / run / 'session.json'
        path.parent.mkdir(parents=True, exist_ok=True)
        path.write_text(json.dumps(record), encoding='utf8')

    def audit(self):
        return build_exploration_history_audit(self.root, {'Scene1': self.world})

    def completed(self):
        record = self.sample()
        record.update(executionMode='saved-route', status='complete', reason='saved-route-complete',
                      stopReason='saved-route-complete', budget=300, settings=dict(budget=300),
                      budgetPolicy=RECORDED_BUDGET_POLICY, landingStartedAt=280., elapsed=340.,
                      home=dict(x=5., y=9.), connected=False, workerActive=False,
                      landing=dict(groundContact=True, disarmed=True, apiControl=False,
                                   positionENU=[8., 13., 0.]),
                      routeExecution=dict(status='completed', completedFrames=14, totalFrames=14,
                                          stopReason='saved-route-complete', requiredBudget=290, sourceDuration=62.))
        return record

    def test_budget_receipt_keeps_preview_estimate_and_observed_return_clock_distinct(self):
        self.write(self.completed())
        audit = self.audit()
        result = audit['scenes']['Scene1']['runs'][0]['receipts']
        self.assertEqual(result['budget'], dict(configuredSeconds=300, requiredExecutionSeconds=290,
                         requiredWithinLimit=True, staticPreviewSeconds=62.,
                         elapsedUntilLandingSeconds=280., measuredWithinLimit=True))
        self.assertEqual(result['landingOffsetFromHomeMeters'], 5.)
        self.assertIs(result['landedAndReleased'], True)
        self.assertIs(result['cameraAndWorkerClosed'], True)
        self.assertEqual(audit['sceneSummary']['Scene1']['completedWithinBudgetAndReleased'], 1)

    def test_interruption_can_have_depth_and_landing_without_completing_all_frames(self):
        record = self.completed()
        record.update(stopReason='return-reserve', landingStartedAt=313., workerActive=True)
        record['routeExecution'].update(status='interrupted', stopReason='return-reserve', completedFrames=8)
        self.write(record)
        audit = self.audit()
        run = audit['scenes']['Scene1']['runs'][0]
        self.assertTrue(run['validatedFlightEvidence'])
        self.assertEqual(run['receipts']['savedRouteOutcome'], 'interrupted')
        self.assertIs(run['receipts']['budget']['measuredWithinLimit'], False)
        self.assertIs(run['receipts']['landedAndReleased'], True)
        self.assertIs(run['receipts']['cameraAndWorkerClosed'], False)
        totals = audit['sceneSummary']['Scene1']
        self.assertEqual((totals['completedSavedRoutesWithDepth'], totals['elapsedAboveConfigured']), (0, 1))

    def test_retained_control_contradicts_an_older_landing_receipt(self):
        record = self.completed()
        record['controlAcquisitionPending'] = True
        self.write(record)
        audit = self.audit()
        self.assertIs(audit['scenes']['Scene1']['runs'][0]['receipts']['landedAndReleased'], False)
        self.assertEqual(audit['sceneSummary']['Scene1']['completedWithinBudgetAndReleased'], 0)

    def test_missing_fields_conflicting_clocks_and_false_completion(self):
        legacy = self.completed()
        del legacy['budgetPolicy'], legacy['workerActive'], legacy['landing']['apiControl']
        self.write(legacy, 'legacy')
        conflict = self.completed()
        conflict['settings']['budget'] = 180
        conflict['routeExecution']['completedFrames'] = 13
        self.write(conflict, 'conflict')
        rejected = self.completed()
        rejected['startup'] = None
        rejected['routeExecution'].update(status='validated', requiredBudget=400)
        self.write(rejected, 'preflight')
        audit = self.audit()
        receipts = {r['runId']: r['receipts'] for r in audit['scenes']['Scene1']['runs']}
        self.assertIsNone(receipts['legacy']['budget']['measuredWithinLimit'])
        self.assertIsNone(receipts['legacy']['cameraAndWorkerClosed'])
        self.assertIsNone(receipts['legacy']['landedAndReleased'])
        self.assertEqual(receipts['conflict']['savedRouteOutcome'], 'unverified')
        self.assertIsNone(receipts['conflict']['budget']['configuredSeconds'])
        self.assertIsNone(receipts['conflict']['budget']['requiredWithinLimit'])
        self.assertEqual(receipts['preflight']['savedRouteOutcome'], 'no-flight-evidence')
        self.assertIsNone(receipts['preflight']['budget']['elapsedUntilLandingSeconds'])
        self.assertEqual(audit['sceneSummary']['Scene1']['requiredAboveConfigured'], 1)
        self.assertEqual(audit['sceneSummary']['Scene1']['completedWithinBudgetAndReleased'], 0)

    def test_bad_counters_and_duplicate_archives_cannot_inflate_measured_run_count(self):
        mismatch = self.completed()
        mismatch['evidence']['metrics'] = dict(coveredArea=3.)
        self.write(mismatch, 'different-snapshot')
        frames = self.completed()
        frames['metrics']['frames'] = True
        self.write(frames, 'bool-frames')
        corrupt = self.completed()
        corrupt['metrics']['coveredArea'] = float('nan')
        self.write(corrupt, 'nonfinite-area')
        self.write(self.completed(), 'original')
        copy = self.root / 'other-session' / 'duplicate' / 'session.json'
        copy.parent.mkdir(parents=True)
        copy.write_bytes((self.root / 'session' / 'original' / 'session.json').read_bytes())
        audit = self.audit()
        self.assertEqual(audit['sceneSummary']['Scene1']['nativeDepthRuns'], 1)
        self.assertEqual(len(audit['readIssues']), 2)
        self.assertEqual(audit['sceneSummary']['Scene6']['records'], 0)

    def test_offline_report_is_rereadable_and_reports_missing_current_maps(self):
        # A missing modern map must not discard measurements on their own archived grid.
        self.write(self.completed())
        base = self.root.parent
        bundle = base / 'coverage_runs'
        bundle.mkdir()
        self.root.rename(bundle / 'exploration')
        dest = base / 'reports' / 'audit.json'
        with patch('coverage_mission.exploration_history_audit.PredictionManager.world',
                   side_effect=FileNotFoundError('no current map')):
            report = audit_archive(base, dest)
            self.assertEqual(report, audit_archive(base, dest))
        self.assertEqual(json.loads(dest.read_text('utf8')), report)
        self.assertEqual(list(dest.parent.iterdir()), [dest])
        self.assertEqual(len(report['currentMapIssues']), 6)
        self.assertEqual(report['sceneSummary']['Scene1']['nativeDepthRuns'], 1)
        self.assertIsNone(report['sceneSummary']['Scene1']['completedWithVerifiedSourceOnCurrentMap'])

    def test_interruption_preserves_evidence_separate_runs_and_empty_scenes(self):
        self.write(self.sample(), 'interrupted')
        readonly = self.sample()
        readonly['mode'] = 'observation'
        self.write(readonly, 'ground')
        self.write(self.sample(), 'another')
        audit = self.audit()
        scene = audit['scenes']['Scene1']
        self.assertEqual(scene['flightEvidenceCount'], 2)
        self.assertEqual(len(scene['runs']), 3)
        self.assertEqual(audit['scenes']['Scene6'], dict(flightEvidenceCount=0, runs=[]))
        by_id = {r['runId']: r for r in scene['runs']}
        self.assertFalse(by_id['ground']['validatedFlightEvidence'])
        historical = by_id['interrupted']
        self.assertEqual(historical['stopReason'], 'user-stop')
        self.assertEqual(historical['coveredArea'], 2.)
        self.assertEqual(historical['spatial'], dict(unseenArea=5., largestUnseenArea=2., componentCount=3, connectivity=4))
        self.assertTrue(historical['currentComparison']['candidateMaskMatch'])
        self.assertIsNone(historical['currentComparison']['sourceGeometryFingerprintMatch'])

    def test_same_area_with_different_candidate_cells_is_not_a_mask_match(self):
        self.write(self.sample())
        self.world.target[0, 0] = False
        self.world.target[1, 0] = True
        run = self.audit()['scenes']['Scene1']['runs'][0]
        self.assertTrue(run['currentComparison']['nativeGridMatch'])
        self.assertFalse(run['currentComparison']['candidateMaskMatch'])
        self.assertEqual(run['spatial']['largestUnseenArea'], 2.)

    def test_existing_airborne_start_and_quality_only_target_cell(self):
        record = self.sample()
        record['startup'] = dict(autoTakeoff=False, startENU=[1, 1, 30], readyENU=[1, 1, 30])
        record['evidence'].update(qualityLimitedCells=[6], unknownCells=[])
        self.write(record)
        run = self.audit()['scenes']['Scene1']['runs'][0]
        self.assertTrue(run['validatedFlightEvidence'])
        self.assertEqual(run['spatial']['unseenArea'], 5.)

    def test_missing_or_corrupt_masks_do_not_create_gap_measurements(self):
        for name, key, value in [('missing-target', 'unknownCells', []), ('wrong-green', 'seenCells', [0, 4]),
                                 ('out-of-range', 'blockedCells', [-1]), ('duplicate', 'seenCells', [1, 1, 4])]:
            record = self.sample()
            record['evidence'][key] = value
            self.write(record, name)
        for run in self.audit()['scenes']['Scene1']['runs']:
            self.assertFalse(run['validatedFlightEvidence'])
            self.assertIsNone(run['spatial'])
            self.assertTrue(run['evidenceIssue'])

    def test_preview_geometry_match_requires_scene_layer_and_route_hash(self):
        record = self.sample()
        route = dict(points=[1, 2])
        source_hash = hashlib.sha256(b'{"points":[1,2]}').hexdigest()
        record['routeExecution'] = dict(sourceId='preview', sourceLayer=0, sourceHash=source_hash)
        preview = dict(id='preview', scene='Scene1', result=dict(layers=[dict(route=route)],
                       geometryFingerprint=geometry_fingerprint(self.world), engineFingerprint='example'))
        folder = self.root.parent / 'prediction'
        folder.mkdir()
        (folder / 'preview.json').write_text(json.dumps(preview), encoding='utf8')
        self.write(record)
        self.assertTrue(self.audit()['scenes']['Scene1']['runs'][0]['currentComparison']['sourceGeometryFingerprintMatch'])
        record['routeExecution']['sourceHash'] = 'changed'
        self.write(record)
        run = self.audit()['scenes']['Scene1']['runs'][0]
        self.assertEqual(run['sourcePreview']['status'], 'unverified')
        self.assertIsNone(run['currentComparison']['sourceGeometryFingerprintMatch'])

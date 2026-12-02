"""Audit saved Scene workflows against native maps, without AirSim calls."""
import argparse
import json
from pathlib import Path
import time

import numpy as np

from .exploration_history_audit import build_exploration_history_audit
from .ground_extent_audit import audit_ground_extent
from .district import atomic_json
from .native_route_audit import audit_native_route
from .probe_visibility_audit import audit_probe_visibility
from .prediction import _preview_route_mask, _segment_safe
from .prediction_maps import verify_scene_maps, SCENES
from .prediction_server import PredictionManager, ROOT


def verify(root=ROOT, scenes=SCENES, *, prediction_folder=None, output=None):
    root = Path(root)
    scenes = tuple(dict.fromkeys(scenes))
    manager = PredictionManager(root)
    if prediction_folder is not None:
        manager.folder = Path(prediction_folder)
    reports = []
    for scene in scenes:
        job = manager.latest(scene)
        if job.get('status') != 'complete':
            raise ValueError(scene+': no compatible complete prediction')
        result, world = job['result'], manager.world(scene)
        area = np.array([cell['area'] for cell in result['cells']])
        known = np.array([cell['known'] for cell in result['cells']])
        assert np.isclose(area.sum(), world.target.sum()*world.resolution**2)
        assert result['predictionOnly'] and result['actualObservedArea'] == 0
        maps = verify_scene_maps(root/'coverage_runs'/'scene-maps'/scene, world=world)
        ground_review = audit_ground_extent(root, scene)
        if ground_review['candidateArea'] != result['targetArea'] or ground_review['knownGroundArea'] != result['knownTargetArea']:
            raise ValueError(scene + ': prediction and ground review denominators differ')
        probes = audit_probe_visibility(root, scene, world)
        if probes['groundReturnArea'] <= 0 or probes['lostArea'] > 0:
            raise ValueError(scene + ': archived depth comparison has no ground sample or lost a baseline match')
        layers = []
        for layer in result['layers']:
            analysis, route = layer['analysis'], layer['route']
            opportunity, reachable = np.zeros(len(area), int), np.zeros(len(area), int)
            for candidate in layer['candidates']:
                union = set().union(*(set(view['visibleCells']) for view in candidate['views']))
                assert union == set(candidate['visibleCells'])
                ids = list(union)
                assert known[ids].all()
                opportunity[ids] += 1
                if candidate['reachableFromStart']:
                    reachable[ids] += 1
                assert np.isclose(area[ids].sum(), candidate['visibleArea'])
            np.testing.assert_array_equal(opportunity, layer['opportunity'])
            np.testing.assert_array_equal(reachable, analysis['reachableOpportunity'])
            for bins in (analysis['opportunityBins'], analysis['reachableOpportunityBins']):
                assert np.isclose(sum(row['area'] for row in bins), area.sum())
                assert np.isclose(next(row['area'] for row in bins if row['key']=='unknown'), area[~known].sum())
            trials = analysis['adaptiveTrials']
            assert len(trials) == layer['sampling']['adaptiveTrials']
            assert sum(trial['accepted'] for trial in trials) == layer['sampling']['adaptiveCount']
            for trial in trials:
                assert np.isclose(trial['afterVisibleArea']-trial['beforeVisibleArea'], trial['newArea'] if trial['accepted'] else 0)
            selected = [row for row in analysis['keySelection']['ranked'] if row['rank'] is not None]
            assert np.isclose(sum(row['marginalArea'] for row in selected), analysis['keySelection']['coveredArea'])
            budget = result['options']['budget']
            assert route['budget'] == budget and np.isfinite(route['duration'])
            if budget is None:
                assert route['budgetRemaining'] is None
            else:
                assert route['duration'] <= budget+1e-6 and np.isclose(route['budgetRemaining'], budget-route['duration'])
            assert route['returnIncluded'] and not route['optimal']
            safe = _preview_route_mask(world, layer['z'], result['options']['clearance'])
            for segment in analysis['candidateSegments']:
                assert segment['safeVerified']
                for a, b in zip(segment['points'], segment['points'][1:]):
                    assert _segment_safe(world, safe, [a['x'],a['y']], [b['x'],b['y']])
            if route['points']:
                poses = [[frame['pose']['x'], frame['pose']['y']] for frame in route['frames']]
                for index, (a, b) in enumerate(zip(poses, poses[1:])):
                    if not _segment_safe(world, safe, a, b):
                        raise ValueError(f"{scene} at {layer['height']} m: frames {index} to {index+1} fail native clearance")
                assert np.isclose(route['initialObservedArea']+sum(leg['newArea'] for leg in route['legs']), route['coveredArea'])
                assert np.isclose(route['initialObservationSeconds']+sum(leg['endTime']-leg['startTime'] for leg in route['legs']), route['duration'])
                assert np.isclose(sum(frame['newArea'] for frame in route['frames']), route['coveredArea'])
                assert np.isclose(area[route['visibleCells']].sum(), route['coveredArea'])
                assert route['legs'][-1]['isReturn']
            layers.append(dict(height=layer['height'], candidates=layer['candidateCount'],
                adaptiveAccepted=layer['sampling']['adaptiveCount'], adaptiveTrials=len(trials),
                keyPoints=len(selected), candidateSegments=len(analysis['candidateSegments']),
                finalLegs=len(route['legs']), decisions=len(route['decisionTrace']),
                predictedArea=route['coveredArea'], predictedCoverage=route['coverage'],
                predictedSeconds=route['duration'], budget=route['budget'], checks='passed'))
            if layer['height'] == 30:
                layers[-1]['nativeRouteVisibility'] = audit_native_route(world, result, layer)
        scene_report = dict(scene=scene, recordId=job['id'], geometryResolution=world.resolution,
            predictionSample=result['effectiveCellSize'], mapChecks=maps,
            targetArea=result['targetArea'], knownTargetArea=result['knownTargetArea'], layers=layers,
            groundReview=ground_review, archivedDepthVisibility=probes)
        previous = root/'coverage_runs'/'prediction'/(scene+'-latest.json')
        if prediction_folder is not None and previous.exists():
            baseline_job = json.loads(previous.read_text('utf8'))
            baseline = baseline_job.get('result', {})
            if (baseline_job.get('id') != job['id'] and baseline_job.get('scene') == scene
                    and baseline_job.get('status') == 'complete' and baseline.get('options') == result['options']
                    and baseline.get('geometryFingerprint') == result['geometryFingerprint']):
                scene_report['priorPreview'] = dict(recordId=baseline_job['id'], layers=[
                    dict(height=l['height'], predictedArea=l['route']['coveredArea'], predictedCoverage=l['route']['coverage'])
                    for l in baseline['layers']])
        reports.append(scene_report)
        print(scene+': native maps, spatial ground review, archived depth and route layers checked', flush=True)
    history = build_exploration_history_audit(root/'coverage_runs'/'exploration', manager.worlds)
    for scene_record in reports:
        scene_record['flightHistory'] = history['scenes'][scene_record['scene']]
    report = dict(schema=2, createdAt=time.time(), status='passed', scenes=reports,
        validation='Offline map, archive and preview consistency checks. Flight acceptance is a separate result.',
        newFlight=False, coverageAcceptance='No new full-scene mission measurements in this audit.')
    report['flightHistoryScope'] = {k:v for k,v in history.items() if k != 'scenes'}
    filename = 'acceptance.json' if set(scenes) == set(SCENES) else 'acceptance-' + '-'.join(scenes) + '.json'
    destination = Path(output) if output is not None else root/'coverage_runs'/'workflow-implementation'/filename
    atomic_json(destination, report)
    return report


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--scenes', nargs='+', choices=SCENES, default=list(SCENES))
    parser.add_argument('--prediction-folder', type=Path, help='Verify a staged set of saved previews')
    parser.add_argument('--output', type=Path, help='Destination for the audit JSON')
    args = parser.parse_args()
    verify(scenes=args.scenes, prediction_folder=args.prediction_folder, output=args.output)

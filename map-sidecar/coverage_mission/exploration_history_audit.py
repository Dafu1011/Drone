"""Audit recorded 8771 coverage, budget and shutdown receipts without AirSim."""
import argparse
import hashlib
import json
import math
from pathlib import Path
import re
import tempfile

import numpy as np
from scipy.ndimage import label

from .prediction_server import ROOT, SCENES, PredictionManager, geometry_fingerprint


RECORDED_BUDGET_POLICY = ('takeoff/offline preflight/landing excluded; '
                          'survey, pause, online planning and return included')


def _read(path):
    def finite_number(token):
        value = float(token)
        if not math.isfinite(value):
            raise ValueError('Archive contains a nonfinite number')
        return value
    return json.loads(path.read_text(encoding='utf-8-sig'), parse_float=finite_number, parse_constant=finite_number)


def _matches_area(first, second):
    return (all(isinstance(v, (int, float, np.integer, np.floating)) and not isinstance(v, bool)
                and math.isfinite(v) for v in (first, second)) and abs(first - second) < 1e-6)


def _indices(evidence, key, size):
    values = evidence[key]
    if not isinstance(values, list):
        raise ValueError(key + ' is not a native index list')
    if not values:
        return np.empty(0, dtype=np.intp)
    indices = np.asarray(values)
    if indices.ndim != 1 or indices.dtype.kind not in 'iu' or indices.min() < 0 or indices.max() >= size:
        raise ValueError(key + ' contains an invalid native index')
    return indices


def _native_masks(evidence, metrics):
    grid = evidence['grid']
    w, h, resolution = grid['width'], grid['height'], grid['resolution']
    if (type(w) is not int or type(h) is not int or min(w, h) < 1 or
            grid.get('rowOrder') != 'south-to-north' or grid.get('nativeStride') != 1 or
            type(resolution) not in (int, float) or not math.isfinite(resolution) or resolution <= 0):
        raise ValueError('Invalid native grid')
    bounds = np.asarray(grid['bounds'], dtype=float)
    if (bounds.shape != (4,) or not np.isfinite(bounds).all() or
            not np.allclose(bounds[2:] - bounds[:2], np.array([w, h]) * resolution, rtol=0, atol=1e-6)):
        raise ValueError('Native grid bounds do not match its dimensions')
    if metrics.get('coverageDomain') != 'depth_confirmed_native_target_ground':
        raise ValueError('Unrecognized coverage domain')
    states = np.asarray(evidence['states'])
    if (states.shape != (w * h,) or states.dtype.kind not in 'iu' or
            not np.isin(states, (0, 1, 2, 3, 4, 6)).all()):
        raise ValueError('Invalid native state raster')
    green = np.zeros(states.size, bool)
    seen = _indices(evidence, 'seenCells', states.size)
    green[seen] = True
    if len(seen) != green.sum() or not np.array_equal(green, states == 2):
        raise ValueError('Green cell indices disagree with the saved native state')

    # State 6 can cover excluded roofs as well as candidate ground. The
    # latest-view target-only lists cover the candidate ground, with overlap.
    target = np.zeros_like(green)
    for key in ('visibleCells', 'blockedCells', 'unknownCells', 'outOfViewCells'):
        target[_indices(evidence, key, states.size)] = True
    if 'qualityLimitedCells' in evidence:
        target[_indices(evidence, 'qualityLimitedCells', states.size)] = True
    if (not target.any() or np.any(target & (states == 0)) or np.any(np.isin(states, (1, 2, 3, 4)) & ~target) or
            not _matches_area(float(target.sum()) * resolution**2, metrics.get('targetArea')) or
            not _matches_area(float(green.sum()) * resolution**2, metrics.get('coveredArea')) or
            not _matches_area(float(green.sum()) / max(1, int(target.sum())), metrics.get('coverage'))):
        raise ValueError('Native candidate mask, green mask or denominator does not reconcile')
    return target.reshape(h, w), green.reshape(h, w)


def _source_preview(folder, scene, route):
    source = route.get('sourceId')
    if not source:
        return None
    result = dict(id=source, status='unverified')
    if not isinstance(source, str) or not re.fullmatch(r'[\w-]+', source):
        return result
    try:
        job = _read(folder / (source + '.json'))
        index = route['sourceLayer']
        if type(index) is not int or index < 0 or job['id'] != source or job['scene'] != scene:
            return result
        preview = job['result']
        raw = json.dumps(preview['layers'][index]['route'], sort_keys=True, separators=(',', ':'), allow_nan=False)
        if hashlib.sha256(raw.encode()).hexdigest() != route['sourceHash']:
            return result
        result.update(status='route-hash-verified', geometryFingerprint=preview.get('geometryFingerprint'),
                      engineFingerprint=preview.get('engineFingerprint'))
    except (KeyError, ValueError, OSError, TypeError, IndexError):
        pass
    return result


def _flight_started(record):
    startup = record.get('startup') or {}
    if type(startup.get('autoTakeoff')) is not bool or not record.get('trail'):
        return False
    start = np.asarray(startup.get('startENU'), dtype=float)
    ready = np.asarray(startup.get('readyENU'), dtype=float)
    return (start.shape == ready.shape == (3,) and np.isfinite(start).all() and np.isfinite(ready).all()
            and (not startup['autoTakeoff'] or bool(ready[2] > start[2])))


def _nonnegative(value):
    if type(value) in (float, int) and value >= 0 and math.isfinite(value):
        return value
    return None


def _budget_receipt(record, route, started):
    # The archived landing clock stops before descent. The last UI elapsed time
    # of an interrupted or unstarted session is not a substitute for this clock.
    limits = [v for v in (record.get('budget'), (record.get('settings') or {}).get('budget')) if v is not None]
    limit = None
    if limits and all(_nonnegative(v) is not None and v > 0 and v == limits[0] for v in limits):
        limit = limits[0]
    required = _nonnegative(route.get('requiredBudget')) if record.get('executionMode') == 'saved-route' else None
    if required == 0:
        required = None
    spent = None
    if started and record.get('budgetPolicy') == RECORDED_BUDGET_POLICY:
        spent = _nonnegative(record.get('landingStartedAt'))

    def within(seconds):
        return None if limit is None or seconds is None else seconds <= limit

    return dict(configuredSeconds=limit, staticPreviewSeconds=_nonnegative(route.get('sourceDuration')),
                requiredExecutionSeconds=required, requiredWithinLimit=within(required),
                elapsedUntilLandingSeconds=spent, measuredWithinLimit=within(spent))


def _all_receipts(pairs):
    # JSON null means the archive cannot answer. An explicit contrary reading is
    # distinct from a legacy snapshot missing a field.
    if any(type(actual) is bool and actual != expected for actual, expected in pairs):
        return False
    return True if all(actual is expected for actual, expected in pairs) else None


def _run_receipts(record, route, started):
    saved = record.get('executionMode') == 'saved-route'
    done, total = route.get('completedFrames'), route.get('totalFrames')
    reasons = [r for r in (record.get('stopReason'), route.get('stopReason')) if r is not None]
    all_frames = type(total) is int and type(done) is int and 0 < total == done
    completed_reason = bool(reasons) and all(r == 'saved-route-complete' for r in reasons)
    if not saved:
        completion = 'not-saved-route'
    elif not started:
        completion = 'no-flight-evidence'
    elif route.get('status') == 'interrupted':
        completion = 'interrupted'
    elif route.get('status') == 'completed' and all_frames and completed_reason:
        completion = 'completed'
    else:
        completion = 'unverified'

    landing = record.get('landing') or {}
    released = _all_receipts([(landing.get('groundContact'), True), (landing.get('disarmed'), True),
                              (landing.get('apiControl'), False)]) if started else None
    if started and (record.get('flightActive') is True or record.get('controlAcquisitionPending') is True):
        released = False
    closed = _all_receipts([(record.get('connected'), False), (record.get('workerActive'), False)])
    home, touchdown = record.get('home') or {}, landing.get('positionENU')
    offset = None
    if (started and landing.get('groundContact') is True and isinstance(home, dict) and
            isinstance(touchdown, list) and len(touchdown) == 3):
        xy = [home.get('x'), home.get('y'), *touchdown[:2]]
        if all(type(v) in (float, int) and math.isfinite(v) for v in xy):
            offset = math.hypot(xy[0] - xy[2], xy[1] - xy[3])
    return dict(savedRouteOutcome=completion, landedAndReleased=released, cameraAndWorkerClosed=closed,
                landingOffsetFromHomeMeters=offset, budget=_budget_receipt(record, route, started))


def _audit_run(path, scene, record, world, current_fingerprint, predictions):
    evidence = record.get('evidence') or {}
    metrics = record.get('metrics') or {}
    grid = evidence.get('grid') or {}
    route = record.get('routeExecution') or {}
    landing = record.get('landing') or {}
    source = _source_preview(predictions, scene, route)
    current = dict(nativeGridMatch=None, candidateMaskMatch=None, sourceGeometryFingerprintMatch=None)
    if current_fingerprint and source and source.get('geometryFingerprint'):
        current['sourceGeometryFingerprintMatch'] = source['geometryFingerprint'] == current_fingerprint
    run = dict(runId=record.get('runId'), sessionId=record.get('sessionId'), record=str(path),
               status=record.get('status'), reason=record.get('reason'), stopReason=record.get('stopReason'),
               mode=record.get('mode'), executionMode=record.get('executionMode'), height=(record.get('settings') or {}).get('height'),
               completedFrames=route.get('completedFrames'), totalFrames=route.get('totalFrames'),
               landedAndReleased=(landing.get('groundContact') is True and landing.get('disarmed') is True
                                  and landing.get('apiControl') is False), sourcePreview=source,
               qualityThresholds=evidence.get('qualityThresholds'), nativeResolution=grid.get('resolution'),
               targetArea=metrics.get('targetArea'), coveredArea=metrics.get('coveredArea'),
               knownGroundArea=metrics.get('knownGroundArea'), coverage=metrics.get('coverage'),
               acceptedFrames=metrics.get('frames'), validatedFlightEvidence=False,
               currentComparison=current, spatial=None)
    started = record.get('mode') == 'exploration' and _flight_started(record)
    run['receipts'] = _run_receipts(record, route, started)
    if not started:
        run['classification'] = 'no-flight-evidence'
        return run
    run['classification'] = 'unverified-flight-evidence'
    try:
        if not record.get('runId') or type(metrics.get('frames')) is not int or metrics['frames'] < 1:
            raise ValueError('Missing run identity or accepted depth frames')
        target, green = _native_masks(evidence, metrics)
        nested = evidence.get('metrics')
        counters = ('frames', 'coverageDomain', 'targetArea', 'coveredArea', 'coverage')
        if nested is not None and (not isinstance(nested, dict) or
                                   any(nested[k] != metrics.get(k) for k in counters if k in nested)):
            raise ValueError('Depth snapshot metrics differ from the run metrics')
    except (KeyError, TypeError, ValueError, OverflowError) as exc:
        run['evidenceIssue'] = str(exc)
        return run
    run.update(classification='measured-flight', validatedFlightEvidence=True)
    areas, count = label(target & ~green)  # Default 2D connectivity shares an edge.
    sizes = np.bincount(areas.ravel(), minlength=count + 1)[1:]
    run['spatial'] = dict(connectivity=4, unseenArea=float(sizes.sum() * grid['resolution']**2),
                          componentCount=count, largestUnseenArea=float(sizes.max() * grid['resolution']**2)
                          if count else 0.)
    if world is not None:
        current['nativeGridMatch'] = bool(target.shape == world.target.shape and
            _matches_area(world.resolution, grid['resolution']) and
            np.allclose(grid['bounds'], world.bounds, rtol=0, atol=1e-6))
        if current['nativeGridMatch']:
            current['candidateMaskMatch'] = np.array_equal(target, world.target)
    return run


def _summarize(runs, with_current_map):
    measured = [r for r in runs if r['validatedFlightEvidence']]
    completed = [r for r in measured if r['receipts']['savedRouteOutcome'] == 'completed']
    finished = [r for r in completed if r['receipts']['landedAndReleased'] is True and
                r['receipts']['budget']['measuredWithinLimit'] is True]
    return dict(records=len(runs), nativeDepthRuns=len(measured), completedSavedRoutesWithDepth=len(completed),
                completedWithinBudgetAndReleased=len(finished),
                completedWithinBudgetReleasedAndClosed=sum(r['receipts']['cameraAndWorkerClosed'] is True for r in finished),
                requiredAboveConfigured=sum(r['receipts']['budget']['requiredWithinLimit'] is False for r in runs),
                elapsedAboveConfigured=sum(r['receipts']['budget']['measuredWithinLimit'] is False for r in runs),
                completedWithVerifiedSourceOnCurrentMap=sum(
                    r['currentComparison']['candidateMaskMatch'] is True and
                    r['currentComparison']['sourceGeometryFingerprintMatch'] is True
                    for r in completed) if with_current_map else None)


def build_exploration_history_audit(runs_dir, current_worlds=None):
    """Audit each saved session separately. runs_dir is the 8771 exploration directory."""
    root = Path(runs_dir)
    if not root.is_dir():
        raise FileNotFoundError(root)
    worlds = current_worlds or {}
    fingerprints = {scene: geometry_fingerprint(world) for scene, world in worlds.items()}
    scenes = {scene: dict(runs=[], flightEvidenceCount=0) for scene in SCENES}
    issues, run_ids = [], set()
    for path in sorted(root.glob('*/*/session.json')):
        try:
            record = _read(path)
            scene = record['scene']
            if scene not in scenes:
                raise ValueError('Unknown scene ' + str(scene))
            run_id, session_id = record.get('runId'), record.get('sessionId')
            if (run_id is not None and run_id != path.parent.name or
                    session_id is not None and session_id != path.parent.parent.name):
                raise ValueError('Archived session or run identity differs from its directory')
            if run_id is not None and run_id in run_ids:
                raise ValueError('Duplicate archived run identity')
            run = _audit_run(path, scene, record, worlds.get(scene), fingerprints.get(scene), root.parent / 'prediction')
            scenes[scene]['runs'].append(run)
            scenes[scene]['flightEvidenceCount'] += int(run['validatedFlightEvidence'])
            if run_id is not None:
                run_ids.add(run_id)
        except (OSError, KeyError, TypeError, ValueError, AttributeError, OverflowError) as exc:
            issues.append(dict(record=str(path), error=str(exc)))
    summary = {scene: _summarize(row['runs'], scene in worlds) for scene, row in scenes.items()}
    return dict(scenes=scenes, sceneSummary=summary, readIssues=issues, newFlight=False,
                budgetClock=RECORDED_BUDGET_POLICY,
                receiptScope='Final available snapshot for each run. Null means insufficient evidence. '
                             'Camera/worker closure at that moment does not identify what triggered it. '
                             'Landing offset is horizontal distance from the recorded home.',
                domain='8771 exploration/session.json, individually audited native candidate ground',
                comparability='Candidate masks require identical registration and cell membership. '
                              'Preview geometry requires a matching route hash. Equal area alone does not establish either. '
                              'Historical measurements keep their own grid and quality rules.')


def audit_archive(root=ROOT, output=None):
    root = Path(root)
    manager = PredictionManager(root)
    worlds, map_issues = {}, []
    for scene in SCENES:
        try:
            worlds[scene] = manager.world(scene)
        except (OSError, KeyError, TypeError, ValueError, RuntimeError) as exc:
            map_issues.append(dict(scene=scene, error=str(exc)))
    report = build_exploration_history_audit(root / 'coverage_runs' / 'exploration', worlds)
    report['currentMapIssues'] = map_issues
    destination = Path(output) if output is not None else root / 'coverage_runs' / 'exploration-history-audit' / 'acceptance.json'
    destination.parent.mkdir(parents=True, exist_ok=True)
    with tempfile.NamedTemporaryFile(dir=destination.parent, prefix=destination.name + '.', suffix='.tmp',
                                     delete=False) as tmp:
        staged = Path(tmp.name)
    try:
        staged.write_text(json.dumps(report, ensure_ascii=False, allow_nan=False, indent=2), encoding='utf-8')
        staged.replace(destination)
    finally:
        staged.unlink(missing_ok=True)
    return report


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--root', type=Path, default=ROOT)
    parser.add_argument('--output', type=Path, help='Write the audit JSON to this path')
    args = parser.parse_args()
    report = audit_archive(args.root, args.output)
    for scene, totals in report['sceneSummary'].items():
        print(f"{scene}: {totals['records']} records, {totals['nativeDepthRuns']} depth-verified runs, "
              f"{totals['completedSavedRoutesWithDepth']} completed saved routes with depth")
    issues = report['readIssues'] + report['currentMapIssues']
    for issue in issues:
        print(issue)
    raise SystemExit(1 if issues else 0)

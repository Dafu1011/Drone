"""Measure contiguous unconfirmed ground on the native, registered scene grid."""
import json
from pathlib import Path

import numpy as np
from scipy import ndimage

from .scene_ground_review import PENDING_CODES, REASONS, RES, file_hash


DEPTH_GROUPS = ('overheadFit', 'overheadHoldout', 'exteriorFit', 'exteriorHoldout')


def _pending_depth_groups(archive, verdict, cell_area):
    if not all(key in archive for key in DEPTH_GROUPS):
        return None  # Older evidence files may not retain the four separate groups.
    groups = np.zeros(verdict.shape, dtype=np.uint8)
    for key in DEPTH_GROUPS:
        values = archive[key]
        if values.shape != verdict.shape:
            raise ValueError(f'Ground evidence group {key} has a different grid')
        groups += np.isfinite(values)
    areas = {str(code): (np.bincount(groups[verdict == code], minlength=len(DEPTH_GROUPS) + 1)
                         * cell_area).tolist() for code in PENDING_CODES}
    return dict(fields=list(DEPTH_GROUPS), areaM2ByNumberOfFiniteGroups=areas)


def _check_published_ground(map_dir, manifest, archive, labels, verdict):
    numeric = manifest.get('numericFile')
    if not numeric:
        return False  # The legacy manifest identifies only the review grid.
    path = map_dir / numeric
    expected_hash = manifest.get('files', {}).get(numeric, {}).get('sha256')
    if expected_hash and file_hash(path) != expected_hash:
        raise ValueError('Published ground map checksum differs from manifest')
    with np.load(path, allow_pickle=False) as data:
        confirmed = labels == 1
        if (str(data['rowOrder']) != manifest['numericRowOrder']
                or not np.array_equal(data['bounds'], archive['bounds'])
                or float(data['resolution']) != manifest['resolution']
                or not np.array_equal(data['GReview'], verdict)
                or not np.array_equal(data['GDomain'], np.choose(labels, [2, 1, 3]))
                or not np.array_equal(data['target'], labels != 2)
                or not np.array_equal(data['groundKnown'] & data['target'], confirmed)
                or not np.array_equal(data['G'][confirmed], archive['ground'][confirmed])):
            raise ValueError('Published ground map differs from the reviewed ground grid')
        display_key = manifest.get('rasters', {}).get('G', {}).get('numericKey')
        if display_key == 'GConfirmed' or 'GConfirmed' in data:
            expected = np.where(confirmed, archive['ground'], np.nan)
            if 'GConfirmed' not in data or not np.array_equal(data['GConfirmed'], expected, equal_nan=True):
                raise ValueError('Published confirmed ground elevation differs from the reviewed ground grid')
    return True


def _pending_patches(pending, verdict, bounds, resolution, threshold):
    components, count = ndimage.label(pending, structure=ndimage.generate_binary_structure(2, 1))
    if not count:
        return 0, None, []
    areas = np.bincount(components.ravel(), minlength=count + 1)[1:] * resolution ** 2
    slices = ndimage.find_objects(components)

    def describe(index):
        rows, cols = slices[index]
        cells = components[rows, cols] == index + 1
        reasons = verdict[rows, cols][cells]
        x, y = bounds[:2]
        return dict(area=float(areas[index]), boundsENU=[
            x + cols.start * resolution, y + rows.start * resolution,
            x + cols.stop * resolution, y + rows.stop * resolution],
            reasonArea={REASONS[code]: float(np.count_nonzero(reasons == code) * resolution ** 2)
                        for code in PENDING_CODES if np.any(reasons == code)})

    # Stable ordering resolves ties by the first cell encountered from south to north.
    ordered = np.argsort(-areas, kind='stable')
    large = [describe(index) for index in ordered if areas[index] >= threshold]
    largest = large[0] if large else describe(ordered[0])
    return count, largest, large


def audit_ground_extent(root, scene, large_area_m2=100.0):
    """Report unconfirmed areas in m²; ENU rectangles use outer cell edges."""
    if not np.isfinite(large_area_m2) or large_area_m2 <= 0:
        raise ValueError('The reported patch area threshold must be positive and finite')
    root = Path(root)
    base = root / 'data' / 'scene-ground-review'
    release = json.loads((base / 'current.json').read_text('utf8'))
    atlas = json.loads((root / 'data' / 'atlas-current.json').read_text('utf-8-sig'))
    entry = release['scenes'][scene]
    summary = entry['review']
    map_dir = root / 'coverage_runs' / 'scene-maps' / scene
    manifest = json.loads((map_dir / 'manifest.json').read_text('utf8'))
    if (atlas['version'] != release['atlas'] or atlas['fingerprint'] != release['fingerprint']
            or atlas['coordinateSystem'] != 'ENU_METERS' or manifest['coordinateSystem'] != atlas['coordinateSystem']
            or manifest['scene'] != scene
            or release['rowOrder'] != 'south-to-north' or manifest['numericRowOrder'] != release['rowOrder']
            or manifest['sourceMetadata']['fingerprint'] != release['fingerprint']
            or manifest['sourceMetadata']['atlasVersion'] != release['atlas']
            or manifest['sourceMetadata']['groundMaskRevision'] != release['version']):
        raise ValueError(f'{scene}: ground release and native map registration differ')
    if release['reasonCodes'] != {str(i): name for i, name in enumerate(REASONS)}:
        raise ValueError(f'{scene}: unrecognized ground verdict codes')
    path = base / release['version'] / (scene + '.npz')
    if file_hash(path) != entry['sha256']:
        raise ValueError(f'{scene}: ground evidence checksum differs from release')
    with np.load(path, allow_pickle=False) as archive:
        if str(archive['signature']) != entry['baseSignature']:
            raise ValueError(f'{scene}: ground evidence signature differs from release')
        labels, previous, verdict = (archive[key] for key in ('labels', 'previousLabels', 'verdict'))
        bounds = archive['bounds'].tolist()
        holdout = archive['holdoutError']
        published = _check_published_ground(map_dir, manifest, archive, labels, verdict)
        depth_groups = _pending_depth_groups(archive, verdict, summary['resolution'] ** 2)
    resolution = summary['resolution']
    shape = (manifest['height'], manifest['width'])
    if (resolution != RES or resolution != manifest['resolution'] or bounds != manifest['bounds']
            or any(layer.shape != shape for layer in (labels, previous, verdict, holdout))
            or len(bounds) != 4 or not np.isfinite(bounds).all()
            or not np.allclose(np.subtract(bounds[2:], bounds[:2]), np.array(shape[::-1]) * resolution,
                               rtol=0, atol=1e-8)):
        raise ValueError(f'{scene}: ground grid dimensions or bounds differ from native map')
    pending = labels == 0
    known = labels == 1
    new = (previous == 0) & known
    if (not np.isin(labels, [0, 1, 2]).all() or not np.isin(previous, [0, 1, 2]).all()
            or not np.isin(verdict, np.arange(len(REASONS))).all()
            or not np.array_equal(pending, np.isin(verdict, PENDING_CODES))
            or not np.array_equal(previous == 1, verdict == 0)
            or not np.array_equal(previous == 2, verdict == 1)
            or not np.array_equal(previous == 2, labels == 2)
            or not np.array_equal(new, np.isin(verdict, [2, 3, 4, 8]))):
        raise ValueError(f'{scene}: verdicts disagree with the previous or reviewed ground labels')
    cell_area = resolution ** 2
    previous_pending = int(np.count_nonzero(previous == 0)) * cell_area
    areas = dict(previousPendingArea=previous_pending, testedArea=previous_pending,
                 newlyVerifiedGroundArea=int(new.sum()) * cell_area,
                 remainingPendingArea=int(pending.sum()) * cell_area,
                 knownGroundArea=int(known.sum()) * cell_area,
                 candidateArea=int(np.count_nonzero(labels != 2)) * cell_area)
    reason_area = {name: float(np.count_nonzero(verdict == code) * cell_area)
                   for code, name in enumerate(REASONS)}
    if any(summary[key] != value for key, value in areas.items()) or reason_area != summary['reasonArea']:
        raise ValueError(f'{scene}: ground areas or reasons differ from release')
    errors = holdout[new]
    if not np.isfinite(errors).all() or np.any((errors < 0) | (errors > .20001)):
        raise ValueError(f'{scene}: new ground lacks valid held-out depth agreement')
    p95 = float(np.percentile(errors, 95)) if errors.size else None
    recorded_p95 = summary['heldoutP95Meters']
    if ((p95 is None) != (recorded_p95 is None)
            or p95 is not None and not np.isclose(p95, recorded_p95)):
        raise ValueError(f'{scene}: held-out depth error differs from release')
    count, largest, large = _pending_patches(pending, verdict, bounds, resolution, large_area_m2)
    return dict(scene=scene, release=release['version'], sha256=entry['sha256'], resolution=resolution,
                coordinateSystem=manifest['coordinateSystem'], rowOrder=release['rowOrder'], boundsENU=bounds,
                connectivity=4, **areas, heldoutP95Meters=p95, remainingPendingCount=count,
                pendingReasonArea={REASONS[code]: reason_area[REASONS[code]] for code in PENDING_CODES},
                publishedGroundMatchesReview=published, pendingDepthGroups=depth_groups,
                largestPendingPatch=largest, largeAreaThreshold=float(large_area_m2),
                largePendingPatches=large, largePendingArea=sum(row['area'] for row in large),
                missionCoverageCredited=False)

"""Replay archived exterior depth hits against optical visibility at the recorded viewpoint."""
import json
from pathlib import Path

import numpy as np

from .prediction import _ray_world, optical_ground_los
from .scene_ground_review import file_hash


GROUND_HEIGHT_TOLERANCE = .25


def _probe_frames(folder, name, expected_hash, scene, world, stamp_history):
    path = folder / (name + '.npz')
    if file_hash(path) != expected_hash:
        raise ValueError(f'{name}: exterior depth archive checksum mismatch')
    meta = json.loads((folder / (name + '.json')).read_text('utf8'))
    if (meta['scene'] != scene or meta['fingerprint'] != world.metadata['fingerprint']
            or meta['resolution'] != world.resolution or meta['bounds'] != list(world.bounds)
            or tuple(meta['shape']) != (world.h, world.w) or len(meta['groups']) != 2):
        raise ValueError(f'{name}: exterior depth archive registration mismatch')
    with np.load(path, allow_pickle=False) as archive:
        indices = [archive['ids0'], archive['ids1']]
        heights = [archive['z0'], archive['z1']]
    for ids, z in zip(indices, heights):
        if (ids.ndim != 1 or ids.dtype.kind not in 'iu' or z.shape != ids.shape
                or not np.isfinite(z).all() or np.any((ids < 0) | (ids >= world.h * world.w))):
            raise ValueError(f'{name}: invalid exterior depth arrays')
    cursors = [0, 0]
    previous_stamp = 0
    for frame in meta['frames']:
        split, n, stamp, station = (frame[key] for key in ('split', 'validCells', 'stamp', 'station'))
        if (any(type(value) is not int for value in (split, n, stamp, station)) or split not in (0, 1)
                or n < 0 or station < 0 or station >= len(meta['groups'][split])
                or stamp <= previous_stamp or stamp in stamp_history):
            raise ValueError(f'{name}: invalid depth frame time, split, count or station')
        previous_stamp = stamp
        stamp_history.add(stamp)
        ned = np.asarray(frame['cameraNED'], dtype=float)
        expected = np.asarray(meta['groups'][split][station], dtype=float)
        if ned.shape != (3,) or expected.shape != (3,) or not np.isfinite([ned, expected]).all():
            raise ValueError(f'{name}: invalid recorded camera position')
        origin = ned[[1, 0, 2]] * [1, 1, -1]
        if np.linalg.norm(origin - expected) >= 1.:
            raise ValueError(f'{name}: recorded depth camera differs from its registered station')
        start, end = cursors[split], cursors[split] + n
        ids = indices[split][start:end]
        if end > len(indices[split]) or np.any(ids[1:] <= ids[:-1]):
            raise ValueError(f'{name}: invalid depth frame slice')
        cursors[split] = end
        if split == 1:
            yield origin, ids, heights[split][start:end]
    if cursors != [len(group) for group in indices]:
        raise ValueError(f'{name}: depth frame counts do not exhaust the archive')


def audit_probe_visibility(root, scene, world):
    """Count native cells reproducible from at least one of their own positive exposure origins."""
    root = Path(root)
    release = json.loads((root / 'data' / 'scene-ground-review' / 'current.json').read_text('utf8'))
    if (world.metadata.get('region') != scene or release['version'] != world.metadata.get('groundMaskRevision')
            or world.metadata.get('atlasVersion') != release['atlas']
            or world.metadata.get('fingerprint') != release['fingerprint']
            or release['rowOrder'] != 'south-to-north'):
        raise ValueError(f'{scene}: probe and world registrations differ')
    entry = release['scenes'][scene]
    sources = entry['sources']
    folder = root / sources['exterior']
    archives = {scene: sources['exteriorSha256']}
    if 'exteriorRefinementSha256' in sources:
        archives[scene + '-refine'] = sources['exteriorRefinementSha256']
    baseline = _ray_world(world)
    reviewed = _ray_world(world, reviewed_ground=True)
    eligible = (world.target & world.known & np.isfinite(world.ground)).ravel()
    ground = world.ground.ravel()
    observed = np.zeros(eligible.shape, bool)
    reproduced = [np.zeros_like(observed), np.zeros_like(observed)]
    frames = 0
    positive_pairs = 0
    stamps = set()
    for name, sha256 in archives.items():
        for origin, ids, z in _probe_frames(folder, name, sha256, scene, world, stamps):
            frames += 1
            # Published G is the test target for both models. Filter using the raw camera height.
            ids = ids[eligible[ids] & (np.abs(z - ground[ids]) <= GROUND_HEIGHT_TOLERANCE)]
            positive_pairs += len(ids)
            observed[ids] = True
            for model, hits in zip((baseline, reviewed), reproduced):
                remaining = ids[~hits[ids]]
                if len(remaining):
                    visible, unknown = optical_ground_los(model, origin, world.points[remaining])
                    hits[remaining[visible & ~unknown]] = True
    if len(stamps) != entry['review']['exteriorFrames'] or not frames:
        raise ValueError(f'{scene}: exterior frame inventory differs from review')
    old, new = reproduced
    cell_area = world.resolution ** 2

    def area(mask):
        return float(np.count_nonzero(mask) * cell_area)

    # The release pins the numerical archives but publishes no digest for their frame metadata.
    metadata_hashes = {name: file_hash(folder / (name + '.json')) for name in archives}
    return dict(scene=scene, release=release['version'], archiveSha256=archives,
                frameMetadataSha256AtAudit=metadata_hashes, split=1, holdoutFrames=frames,
                resolution=world.resolution, groundHeightToleranceMeters=GROUND_HEIGHT_TOLERANCE,
                positiveFrameCellPairs=positive_pairs, groundReturnCells=int(observed.sum()), groundReturnArea=area(observed),
                baselineReproducedArea=area(old), reviewedReproducedArea=area(new),
                baselineMissedArea=area(observed & ~old), reviewedMissedArea=area(observed & ~new),
                gainedArea=area(new & ~old), lostArea=area(old & ~new), actualObservedArea=0.,
                evidence='Archived positive depth returns used by ground review; counted once per native cell, '
                         'requiring agreement from at least one recorded origin that returned that cell. '
                         'Missing returns supply no negative examples.')

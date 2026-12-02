"""Scene identity from fixed, unambiguous static anchors (read-only RPCs).

Actor names are not globally unique across streamed levels. Never query a
duplicate name for identity: AirSim may resolve a different instance on reload.
The inventory supplies a fixed reference; legacy atlas IDs remain valid only
after the original hash is reproduced and the unique anchors are checked.
"""
from collections import Counter
import hashlib
import json
import math
from pathlib import Path

PREFIXES = ('StaticMeshActor', 'CBD', 'JZ', 'GUOSHOU')
DATA = Path(__file__).resolve().parent / 'data'
POSITION_TOLERANCE = 0.05  # metres; compare distances, not rounded hash bins
ANCHOR_COUNT = 256


def _digest(value):
    return hashlib.sha256(json.dumps(value, separators=(',', ':')).encode()).hexdigest()


def _counts(names):
    return Counter(n for n in names if n.startswith(PREFIXES))


def _sample(names, count):
    return names[::max(1, len(names) // count)]


def _anchor_names(counts):
    unique = sorted(n for n, count in counts.items() if count == 1)
    # Also retain every unambiguous anchor used by the legacy verifier.
    legacy = _sample(sorted(counts), 48)
    names = sorted(set(_sample(unique, ANCHOR_COUNT)) |
                   {n for n in legacy if counts[n] == 1})
    if len(names) < 3:
        raise RuntimeError('Insufficient unique static scene anchors for map identity')
    return names


def _position(client, name):
    p = client.simGetObjectPose(name).position
    xyz = [p.x_val, p.y_val, p.z_val]
    if not all(math.isfinite(v) for v in xyz):
        raise RuntimeError('Invalid scene anchor position: ' + name)
    return xyz


def capture_scene_reference(client, names=None):
    """Capture a new v2 reference, independent of any currently selected atlas."""
    counts = _counts(client.simListSceneObjects() if names is None else names)
    reference = dict(schema=2, objectCounts=sorted(counts.items()),
                     anchors=[[n, *_position(client, n)] for n in _anchor_names(counts)])
    return dict(reference, fingerprint=_digest(reference))


def _load_reference(data):
    path = Path(data) / 'scene-inventory.json'
    if not path.exists():
        return None
    inventory = json.loads(path.read_text(encoding='utf-8-sig'))
    if 'sceneIdentity' in inventory:
        reference = inventory['sceneIdentity']
        payload = {k: reference[k] for k in ('schema', 'objectCounts', 'anchors')}
        if (payload['schema'] != 2 or _digest(payload) != reference['fingerprint'] or
                reference['fingerprint'] != inventory['sceneFingerprint']):
            raise ValueError('Inventory scene identity is inconsistent')
        counts = dict(reference['objectCounts'])
        if (len(reference['anchors']) < 3 or
                len({row[0] for row in reference['anchors']}) != len(reference['anchors']) or
                any(counts.get(row[0]) != 1 or len(row) != 4 or
                    not all(math.isfinite(v) for v in row[1:]) for row in reference['anchors'])):
            raise ValueError('Inventory contains invalid or ambiguous scene anchors')
        return reference

    # Legacy migration needs the RAW list: the old inventory discarded duplicates.
    names = inventory.get('rawObjectNames')
    if names is None:
        names_path = Path(data) / 'object_names.json'
        if not names_path.exists():
            raise ValueError('Legacy identity needs the original raw object_names.json')
        names = json.loads(names_path.read_text(encoding='utf-8-sig'))
    counts = _counts(names)
    objects = {o['name']: [o['north'], o['east'], -o['up']]
               for o in inventory['objects'] if o['name'].startswith(PREFIXES)}
    if set(counts) != set(objects):
        raise ValueError('Raw object names do not match the atlas inventory')
    legacy = [[n, *[round(v, 1) for v in objects[n]]]
              for n in _sample(sorted(objects), 48)]
    if _digest(legacy) != inventory['sceneFingerprint']:
        raise ValueError('Legacy inventory does not reproduce its atlas fingerprint')
    return dict(schema=1, fingerprint=inventory['sceneFingerprint'],
                objectCounts=sorted(counts.items()),
                anchors=[[n, *objects[n]] for n in _anchor_names(counts)])


def inspect_scene_identity(client, data=None):
    """Resolve a canonical identity and explain any reference mismatch.

    A different scene gets a fresh v2 ID, so surveying a new map still works.
    No atlas, calibration, inventory, or simulator state is changed here.
    """
    counts = _counts(client.simListSceneObjects())
    reference_error = None
    try:
        reference = _load_reference(DATA if data is None else data)
    except (ValueError, KeyError, TypeError, OSError) as exc:
        reference = None
        reference_error = str(exc)
    differences = []
    if reference:
        expected_counts = dict(reference['objectCounts'])
        for n in sorted(set(counts) | set(expected_counts)):
            if counts[n] != expected_counts.get(n, 0):
                differences.append(dict(name=n, reason='object_count_changed',
                                        expected=expected_counts.get(n, 0), actual=counts[n]))
        for n, *expected in reference['anchors']:
            if counts[n] != 1:
                continue  # missing/ambiguous is already a hard count mismatch
            actual = _position(client, n)
            distance = math.dist(actual, expected)
            if distance > POSITION_TOLERANCE:
                differences.append(dict(name=n, reason='anchor_moved',
                                        expected=expected, actual=actual, metres=round(distance, 4)))
        if not differences:
            return dict(fingerprint=reference['fingerprint'], matchedReference=True,
                        referenceSchema=reference['schema'], checkedAnchors=len(reference['anchors']),
                        excludedDuplicateNames=sum(v > 1 for v in counts.values()), differences=[])
    # Do not read ambiguous poses even when a reference is absent or rejected.
    fresh = capture_scene_reference(client, list(counts.elements()))
    return dict(fingerprint=fresh['fingerprint'], matchedReference=False,
                referenceFingerprint=reference['fingerprint'] if reference else None,
                referenceError=reference_error, differences=differences,
                checkedAnchors=len(reference['anchors']) if reference else 0,
                excludedDuplicateNames=sum(v > 1 for v in counts.values()))


def scene_identity(client):
    return inspect_scene_identity(client)['fingerprint']


def verify_scene_identity(client, expected, data=None):
    report = inspect_scene_identity(client, data)
    if report['fingerprint'] != expected:
        detail = json.dumps(dict(expected=expected, actual=report['fingerprint'],
                                 referenceError=report.get('referenceError'),
                                 differenceCount=len(report['differences']),
                                 differences=report['differences'][:8]), ensure_ascii=False)
        raise RuntimeError('Atlas fingerprint does not match current simulator: ' + detail)
    return report

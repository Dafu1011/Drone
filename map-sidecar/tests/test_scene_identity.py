"""Regression coverage for duplicate actor names and fail-closed map identity."""
import hashlib
import json
from pathlib import Path
import tempfile
from types import SimpleNamespace
import unittest
from unittest.mock import Mock, patch

from scene_identity import capture_scene_reference, inspect_scene_identity, verify_scene_identity


class FakeClient:
    def __init__(self):
        self.positions = {'StaticMeshActor_%02d' % i: [float(i), float(i * 2), -1.]
                          for i in range(12)}
        self.names = list(self.positions) + ['StaticMeshActor_00'] * 2
        self.queried = []

    def simListSceneObjects(self):
        return list(self.names)

    def simGetObjectPose(self, name):
        self.queried.append(name)
        x, y, z = self.positions[name]
        return SimpleNamespace(position=SimpleNamespace(x_val=x, y_val=y, z_val=z))


class SceneIdentityTests(unittest.TestCase):
    def setUp(self):
        self.tmp = tempfile.TemporaryDirectory()
        self.addCleanup(self.tmp.cleanup)
        self.data = Path(self.tmp.name)
        self.client = FakeClient()

    def legacy(self):
        anchors = [[n, *[round(v, 1) for v in xyz]] for n, xyz in sorted(self.client.positions.items())]
        fingerprint = hashlib.sha256(json.dumps(anchors, separators=(',', ':')).encode()).hexdigest()
        inventory = dict(sceneFingerprint=fingerprint, objects=[
            dict(name=n, north=xyz[0], east=xyz[1], up=-xyz[2])
            for n, xyz in self.client.positions.items()])
        (self.data / 'scene-inventory.json').write_text(json.dumps(inventory), encoding='utf8')
        (self.data / 'object_names.json').write_text(json.dumps(self.client.names), encoding='utf8')
        return fingerprint

    def v2(self):
        reference = capture_scene_reference(self.client)
        (self.data / 'scene-inventory.json').write_text(json.dumps(dict(
            sceneFingerprint=reference['fingerprint'], sceneIdentity=reference)), encoding='utf8')
        self.client.queried.clear()
        return reference['fingerprint']

    def test_legacy_duplicate_resolution_changes_do_not_invalidate_atlas(self):
        expected = self.legacy()
        self.client.positions['StaticMeshActor_00'] = [8000., -3000., -90.]
        self.client.names.reverse()
        report = verify_scene_identity(self.client, expected, self.data)
        self.assertEqual(report['checkedAnchors'], 11)
        self.assertEqual(report['referenceSchema'], 1)
        self.assertEqual(report['excludedDuplicateNames'], 1)
        self.assertNotIn('StaticMeshActor_00', self.client.queried)

    def test_unique_anchor_movement_is_rejected_with_coordinates(self):
        for schema in (1, 2):
            with self.subTest(schema=schema):
                self.client = FakeClient()
                expected = self.legacy() if schema == 1 else self.v2()
                self.client.positions['StaticMeshActor_03'][0] += 10
                with self.assertRaisesRegex(RuntimeError, 'anchor_moved.*expected.*actual'):
                    verify_scene_identity(self.client, expected, self.data)

    def test_missing_added_and_newly_ambiguous_objects_are_rejected(self):
        for change in ('missing', 'added', 'duplicate'):
            with self.subTest(change=change):
                self.client = FakeClient()
                expected = self.legacy()
                if change == 'missing':
                    self.client.names.remove('StaticMeshActor_03')
                elif change == 'added':
                    self.client.names.append('CBD_new')
                    self.client.positions['CBD_new'] = [1., 2., 3.]
                else:
                    self.client.names.append('StaticMeshActor_03')
                with self.assertRaisesRegex(RuntimeError, 'object_count_changed'):
                    verify_scene_identity(self.client, expected, self.data)

    def test_v2_fixed_reference_accepts_small_motion_across_rounding_boundary(self):
        self.client.positions['StaticMeshActor_03'][0] = 3.049
        expected = self.v2()
        self.client.positions['StaticMeshActor_03'][0] = 3.051
        report = verify_scene_identity(self.client, expected, self.data)
        self.assertTrue(report['matchedReference'])
        self.assertNotIn('StaticMeshActor_00', self.client.queried)

    def test_tolerance_is_euclidean_not_per_axis(self):
        expected = self.v2()
        self.client.positions['StaticMeshActor_03'] = [3.04, 6.04, -1.]
        with self.assertRaisesRegex(RuntimeError, 'anchor_moved'):
            verify_scene_identity(self.client, expected, self.data)

    def test_invalid_positions_never_pass(self):
        expected = self.legacy()
        self.client.positions['StaticMeshActor_03'][0] = float('nan')
        with self.assertRaisesRegex(RuntimeError, 'Invalid scene anchor position'):
            verify_scene_identity(self.client, expected, self.data)

    def test_legacy_reference_must_reproduce_original_hash(self):
        expected = self.legacy()
        path = self.data / 'scene-inventory.json'
        inventory = json.loads(path.read_text())
        inventory['objects'][3]['north'] += 10
        path.write_text(json.dumps(inventory))
        with self.assertRaisesRegex(RuntimeError, 'does not reproduce'):
            verify_scene_identity(self.client, expected, self.data)

    def test_missing_raw_legacy_list_cannot_authorize_compatibility(self):
        expected = self.legacy()
        (self.data / 'object_names.json').unlink()
        with self.assertRaisesRegex(RuntimeError, 'original raw object_names'):
            verify_scene_identity(self.client, expected, self.data)

    def test_corrupt_v2_reference_cannot_authorize_moved_scene(self):
        expected = self.v2()
        path = self.data / 'scene-inventory.json'
        inventory = json.loads(path.read_text())
        inventory['sceneIdentity']['anchors'][0][1] += 20
        path.write_text(json.dumps(inventory))
        self.client.positions['StaticMeshActor_03'][0] += 10
        with self.assertRaisesRegex(RuntimeError, 'identity is inconsistent'):
            verify_scene_identity(self.client, expected, self.data)

    def test_fresh_identity_is_order_independent_and_excludes_duplicates(self):
        before = inspect_scene_identity(self.client, self.data)['fingerprint']
        self.client.positions['StaticMeshActor_00'] = [-500., 0., 0.]
        self.client.names.reverse()
        after = inspect_scene_identity(self.client, self.data)['fingerprint']
        self.assertEqual(before, after)
        self.assertNotIn('StaticMeshActor_00', self.client.queried)

    def test_insufficient_unique_anchors_fail(self):
        self.client.names = ['StaticMeshActor_00'] * 4 + ['StaticMeshActor_01']
        with self.assertRaisesRegex(RuntimeError, 'Insufficient unique'):
            inspect_scene_identity(self.client, self.data)

    def test_live_adapter_refuses_mismatch_before_acquiring_control(self):
        from coverage_mission.airsim_adapter import AirSimAdapter
        expected = self.legacy()
        self.client.positions['StaticMeshActor_03'][0] += 10
        self.client.ping = Mock(return_value=True)
        self.client.enableApiControl = Mock()
        self.client.armDisarm = Mock()
        world = SimpleNamespace(metadata=dict(source='atlas', fingerprint=expected))
        api = SimpleNamespace(MultirotorClient=Mock(return_value=self.client))
        with patch.dict('sys.modules', fast_rpc=SimpleNamespace(), airsim=api), patch('scene_identity.DATA', self.data):
            with self.assertRaisesRegex(RuntimeError, 'anchor_moved'):
                AirSimAdapter(world, control=True)
        self.client.enableApiControl.assert_not_called()
        self.client.armDisarm.assert_not_called()


if __name__ == '__main__':
    unittest.main()

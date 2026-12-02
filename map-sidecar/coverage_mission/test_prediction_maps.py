"""Offline checks for the exported geographic maps; no AirSim client is used."""
import json
from pathlib import Path
from tempfile import TemporaryDirectory
import unittest

import numpy as np
from PIL import Image

from .prediction_maps import export_scene_maps, verify_scene_maps, _flyability_reasons
from .prediction import _safe_mask
from .world import World


class PredictionMapExportsTests(unittest.TestCase):
    def world(self):
        surface = np.zeros((18,22),float)
        surface[11:15,9:12] = 27.
        surface[3,3] = np.nan
        ground = np.zeros_like(surface)
        target = np.ones_like(surface,bool)
        target[11:15,9:12] = False
        world = World([100.,200.,122.,218.],1.,surface,ground,target,
                      metadata=dict(source='synthetic',coordinateSystem='ENU_METERS'))
        world.calibration_labels = np.where(target,1,2).astype(np.uint8)
        world.known[7:9,15:17] = False  # G unknown, H is measured and may permit high flight.
        world.calibration_labels[~world.known] = 0
        return world

    def test_native_data_masks_and_north_up_alignment_survive_export(self):
        world = self.world()
        with TemporaryDirectory() as folder:
            result = export_scene_maps(folder,'Scene3',world=world,heights=(20,30,50),clearance=1)
            out = Path(folder)/'coverage_runs/scene-maps/Scene3'
            manifest = json.loads((out/'manifest.json').read_text(encoding='utf-8'))
            self.assertEqual(manifest['resolution'],1.)
            self.assertEqual(manifest['numericRowOrder'],'south-to-north')
            self.assertEqual(manifest['imageRowOrder'],'north-to-south')
            self.assertEqual(manifest['actualObservedArea'],0.)
            self.assertEqual(result['area']['unknownCandidateGround'],5.)
            with np.load(out/'maps.npz') as data:
                self.assertTrue(np.isnan(data['H'][3,3]))
                self.assertFalse(data['obstacleKnown'][3,3])
                self.assertFalse(data['groundKnown'][7,15])
                self.assertTrue(data['F_20m'][7,15])
                self.assertFalse(data['F_20m'][12,10])
                self.assertTrue(data['F_30m'][12,10])
                with Image.open(out/'F-20m.png') as image:
                    self.assertEqual(image.size,(22,18))
                    self.assertEqual(image.getpixel((15,18-1-7))[:3],(36,169,133))
            self.assertTrue(all(verify_scene_maps(out,world=world).values()))

    def test_verifier_rejects_saved_flyability_over_an_unknown_obstacle(self):
        with TemporaryDirectory() as folder:
            export_scene_maps(folder,'Scene1',world=self.world(),clearance=1)
            out = Path(folder)/'coverage_runs/scene-maps/Scene1'
            with np.load(out/'maps.npz') as data:
                arrays = {key:data[key].copy() for key in data.files}
            arrays['F'][:,3,3] = True
            np.savez_compressed(out/'maps.npz',**arrays)
            with self.assertRaises(AssertionError):
                verify_scene_maps(out)

    def test_confirmed_elevation_excludes_unknown_and_outside_but_keeps_zero(self):
        world = self.world()
        world.ground[7,15] = .25  # A finite estimate in an unconfirmed cell.
        world.ground[4,6] = 1.75
        with TemporaryDirectory() as folder:
            manifest = export_scene_maps(folder, 'Scene4', world=world, clearance=1)
            out = Path(folder)/'coverage_runs/scene-maps/Scene4'
            elevation = manifest['rasters']['G']
            with np.load(out/'maps.npz') as data:
                raw, confirmed = data[elevation['rawNumericKey']], data[elevation['numericKey']]
                self.assertEqual(raw[7,15], .25)
                self.assertTrue(np.isnan(confirmed[7,15]))
                self.assertTrue(np.isnan(confirmed[12,10]))  # Outside the candidate domain.
                self.assertEqual(confirmed[4,6], 1.75)
                self.assertEqual(confirmed[4,5], 0.)
                arrays = {key:data[key] for key in data.files}
            arrays['GConfirmed'][7,15] = raw[7,15]
            np.savez_compressed(out/'maps.npz', **arrays)
            with self.assertRaisesRegex(AssertionError, 'confirmedGroundElevationMatchesDomain'):
                verify_scene_maps(out)
            del arrays['GConfirmed']
            np.savez_compressed(out/'maps.npz', **arrays)
            with self.assertRaisesRegex(AssertionError, 'missing.*GConfirmed'):
                verify_scene_maps(out)
            del elevation['numericKey']
            (out/'manifest.json').write_text(json.dumps(manifest), encoding='utf8')
            self.assertTrue(all(verify_scene_maps(out).values()))  # Historical export.

    def test_flyability_reason_separates_body_clearance_unknown_and_edge(self):
        world = self.world()
        low = _flyability_reasons(world, 20, 1, _safe_mask(world, 20, 1))
        self.assertEqual(low[12,10], 2)  # Inside a 27 m building.
        self.assertEqual(low[12,8], 4)   # Clear column, but too near the building.
        self.assertEqual(low[3,3], 0)   # Unknown H at this cell.
        self.assertEqual(low[3,4], 5)   # Known H, unknown neighbouring column.
        self.assertEqual(low[0,0], 6)   # Map edge cannot certify the safety footprint.
        self.assertEqual(low[7,15], 1)  # Uncertain G does not erase measured H.
        margin = _flyability_reasons(world, 28, 1, _safe_mask(world, 28, 1))
        self.assertEqual(margin[12,10], 3)
        high = _flyability_reasons(world, 30, 1, _safe_mask(world, 30, 1))
        self.assertEqual(high[12,10], 1)
        for z, reason in ((20,low),(28,margin),(30,high)):
            np.testing.assert_array_equal(reason == 1, _safe_mask(world,z,1))

    def test_detailed_class_areas_and_relative_height_keep_unknown_evidence(self):
        with TemporaryDirectory() as folder:
            manifest = export_scene_maps(folder,'Scene2',world=self.world(),clearance=1)
            self.assertEqual(manifest['schema'],2)
            for layer in manifest['layers']:
                self.assertAlmostEqual(sum(row['area'] for row in layer['flyabilityClasses']), manifest['area']['roi'])
                safe = next(row for row in layer['flyabilityClasses'] if row['key']=='safe')
                self.assertEqual(safe['area'], layer['freeArea'])
            with np.load(Path(folder)/'coverage_runs/scene-maps/Scene2/maps.npz') as data:
                self.assertTrue(np.isnan(data['HRelative'][7,15]))
                self.assertTrue(np.isfinite(data['H'][7,15]))
                self.assertEqual(data['GDomain'][7,15],2)
                self.assertEqual(data['GDomain'][12,10],3)
                self.assertEqual(data['HRelative'][12,10],27.)
                np.testing.assert_array_equal(data['FReason']==1,data['F'])


if __name__ == '__main__':
    unittest.main()

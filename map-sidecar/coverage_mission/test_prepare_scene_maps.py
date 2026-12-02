"""Catalog semantics: distinguish three resolutions and never call flight code."""
import json
from pathlib import Path
from tempfile import TemporaryDirectory
import unittest
from unittest.mock import patch

from .prepare_scene_maps import write_catalog


class SceneMapCatalogTests(unittest.TestCase):
    def assets(self, folder):
        root = Path(folder)
        maps_folder = root/'coverage_runs/scene-maps/Scene1'
        imagery_folder = root/'coverage_runs/prediction-imagery/Scene1'
        prediction_folder = root/'coverage_runs/prediction'
        for path in (maps_folder, imagery_folder, prediction_folder):
            path.mkdir(parents=True)
        bounds = [0., 0., 10., 10.]
        maps = dict(scene='Scene1', bounds=bounds, numericFile='maps.npz', resolution=.5,
            width=20, height=20, numericRowOrder='south-to-north', imageRowOrder='north-to-south',
            geometryFingerprint='geometry', groundDatum=1., clearance=3., heightReference='datum',
            area={}, checks={'sourceArraysUnchanged':True}, layers=[dict(heightAboveDatum=h,image='F-%dm.png'%h) for h in (20,30,50)],
            rasters=dict(G=dict(image='G.png'),H=dict(image='H.png')))
        imagery = dict(scene='Scene1', bounds=bounds, resolution=.1, pixelMeters=[.1,.1],
            width=100,height=100,rowOrder='north-to-south',upsampled=False,downsampled=False,
            missingPixels=0,sourceSignature='rgb',sha256='hash',pngBytes=1,imageryMeaning='Native RGB')
        job = dict(scene='Scene1',id='fixture',status='complete',result=dict(
            geometryFingerprint='geometry',engineFingerprint='engine',predictionOnly=True,actualObservedArea=0.,
            options=dict(budget=300.),world=dict(resolution=.5),effectiveCellSize=5.,displayGrid=dict(resolution=1.),
            layers=[dict(height=h,route=dict(coveredArea=50.,coverage=.5)) for h in (20,30,50)]))
        for path, value in ((maps_folder/'manifest.json',maps), (imagery_folder/'metadata.json',imagery),
                            (prediction_folder/'Scene1-latest.json',job)):
            path.write_text(json.dumps(value),encoding='utf-8')
        for name in ('maps.npz','G.png','H.png','F-20m.png','F-30m.png','F-50m.png'):
            (maps_folder/name).write_bytes(b'fixture')
        (imagery_folder/'background.png').write_bytes(b'fixture')
        return root

    @patch('coverage_mission.prepare_scene_maps.prepare_predictions', side_effect=AssertionError('Must not rebuild'))
    @patch('coverage_mission.prepare_scene_maps.engine_fingerprint', return_value='engine')
    def test_catalog_keeps_resolution_and_budget_meanings_separate(self, engine, rebuild):
        with TemporaryDirectory() as folder:
            root = self.assets(folder)
            catalog = write_catalog(root, ['Scene1'])
            entry = catalog['scenes'][0]
            self.assertEqual(catalog['status'],'complete')
            self.assertEqual(entry['maps']['resolution'],.5)
            self.assertEqual(entry['imagery']['resolution'],.1)
            self.assertEqual(entry['prediction']['sampleResolution'],5.)
            self.assertEqual(entry['prediction']['options']['budget'],300.)
            self.assertEqual(entry['prediction']['layers'][0]['predictedCoverage'],.5)
            self.assertEqual(catalog['actualObservedArea'],0.)
            rebuild.assert_not_called()

    @patch('coverage_mission.prepare_scene_maps.engine_fingerprint', return_value='changed-engine')
    def test_stale_prediction_is_not_promoted_and_misaligned_imagery_is_rejected(self, engine):
        with TemporaryDirectory() as folder:
            root = self.assets(folder)
            catalog = write_catalog(root, ['Scene1'])
            self.assertEqual(catalog['status'],'maps_ready')
            self.assertEqual(catalog['scenes'][0]['prediction']['status'],'stale')
            path = root/'coverage_runs/prediction-imagery/Scene1/metadata.json'
            metadata = json.loads(path.read_text(encoding='utf-8'))
            metadata['bounds'] = [0.,1.,10.,11.]
            path.write_text(json.dumps(metadata),encoding='utf-8')
            with self.assertRaisesRegex(ValueError,'bounds disagree'):
                write_catalog(root, ['Scene1'])


if __name__ == '__main__':
    unittest.main()

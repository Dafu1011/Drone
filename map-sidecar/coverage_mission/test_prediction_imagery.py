"""Native imagery cropping, georeferencing and truthful resolution tests."""
import copy
import json
from pathlib import Path
import tempfile
import unittest
from unittest.mock import patch

import numpy as np
from PIL import Image

from .prediction_imagery import export_scene_imagery


class PredictionImageryTests(unittest.TestCase):
    def setUp(self):
        self.temp = tempfile.TemporaryDirectory()
        self.root = Path(self.temp.name)
        self.folder = self.root/'data'/'atlases'/'fixture'
        self.folder.mkdir(parents=True)
        self.manifest = dict(version='fixture', fingerprint='fixture-identity', tiles=[])
        self.images = []
        for index, name in enumerate(('west', 'east')):
            x = index*.4
            tile = dict(id=name, bounds=[x, 0, x+.4, .4], coreBounds=[x, 0, x+.4, .4],
                        resolution=.1, kind='district-detail', status='captured')
            self.manifest['tiles'].append(tile)
            image = np.zeros((4, 4, 3), dtype=np.uint8)
            image[:, :, 0] = (np.arange(4)+index*4)[None, :]*20
            image[:, :, 1] = np.arange(4)[:, None]*40
            image[:, :, 2] = 100
            self.images.append(image)
            Image.fromarray(image).save(self.folder/(name+'-rgb.png'))

    def tearDown(self):
        self.temp.cleanup()

    def test_crop_preserves_native_pixels_and_north_to_south_rows_across_seam(self):
        path, meta = export_scene_imagery(self.root, self.manifest, 'Scene3', [.2, .1, .6, .4])
        actual = np.array(Image.open(path))
        expected = np.concatenate((self.images[0][:3, 2:], self.images[1][:3, :2]), axis=1)
        np.testing.assert_array_equal(actual, expected)
        self.assertEqual([meta['width'], meta['height']], [4, 3])
        self.assertEqual(meta['sourceTileCount'], 2)
        self.assertEqual(meta['missingPixels'], 0)
        self.assertAlmostEqual(meta['resolution'], .1)
        self.assertFalse(meta['upsampled'])
        self.assertFalse(meta['downsampled'])

    def test_missing_native_tile_is_not_replaced_by_coarse_display_pyramid(self):
        display = dict(self.manifest['tiles'][1], id='display', kind='display-detail', resolution=.25)
        self.manifest['tiles'].append(display)
        Image.new('RGB', (4, 4), 'red').save(self.folder/'display-rgb.png')
        (self.folder/'east-rgb.png').unlink()
        with self.assertRaisesRegex(ValueError, 'Missing native RGB tile'):
            export_scene_imagery(self.root, self.manifest, 'Scene1', [0, 0, .8, .4])

    def test_incomplete_tile_coverage_is_explicit_failure(self):
        self.manifest['tiles'][1]['coreBounds'][0] = .5
        with self.assertRaisesRegex(ValueError, 'uncovered output pixels'):
            export_scene_imagery(self.root, self.manifest, 'Scene1', [0, 0, .8, .4])

    def test_size_limit_reports_true_downsampled_resolution(self):
        _, meta = export_scene_imagery(self.root, self.manifest, 'Scene1', [0, 0, .8, .4], max_dimension=4)
        self.assertEqual([meta['width'], meta['height']], [4, 2])
        self.assertAlmostEqual(meta['resolution'], .2)
        self.assertTrue(meta['downsampled'])
        self.assertFalse(meta['upsampled'])

    def test_incorrect_native_pixel_dimensions_cannot_be_upsampled(self):
        Image.new('RGB', (2, 2), 'red').save(self.folder/'east-rgb.png')
        with self.assertRaisesRegex(ValueError, 'would require upsampling'):
            export_scene_imagery(self.root, self.manifest, 'Scene1', [0, 0, .8, .4])

    def test_persisted_cache_is_reused_and_invalidated_when_source_changes(self):
        args = (self.root, self.manifest, 'Scene1', [0, 0, .8, .4])
        path, first = export_scene_imagery(*args)
        with patch('coverage_mission.prediction_imagery.Image.open', side_effect=AssertionError('unnecessary decode')):
            self.assertEqual(export_scene_imagery(*args)[1], first)
        Image.new('RGB', (4, 4), 'red').save(self.folder/'east-rgb.png')
        _, second = export_scene_imagery(*args)
        self.assertNotEqual(first['sourceSignature'], second['sourceSignature'])
        self.assertNotEqual(first['sha256'], second['sha256'])
        self.assertEqual(Image.open(path).getpixel((7, 3)), (255, 0, 0))


if __name__ == '__main__':
    unittest.main()

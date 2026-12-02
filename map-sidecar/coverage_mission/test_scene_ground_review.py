import tempfile
import unittest
from pathlib import Path
from types import SimpleNamespace

import numpy as np

from .prediction import _cells
from .scene_calibration import refine_parked_columns
from .scene_ground_review import (adjudicate, review_open_ground, reviewed_vertical_upper,
                                  _reviewed_upper_bounds, base_signature)
from .world import World


class GroundReviewTests(unittest.TestCase):
    def test_unknown_coarse_floor_needs_independent_returns_across_every_child(self):
        # Reproduce the 1 m base and the 0.5 m review at the Scene3 landing site.
        raw = np.ones((1, 9))
        original = World([0, 0, 9, 1], 1., raw.copy(), raw.copy(), np.ones_like(raw, bool))
        original.calibration_labels = np.zeros_like(raw, np.uint8)
        original.known[:] = False
        original.calibration_labels[0, 4] = 1
        original.known[0, 4] = True
        original.ground[0, 6] = .2  # Distinct top in the base survey.
        shape = (2, 18)
        reviewed = World(original.bounds, .5, np.ones(shape), np.full(shape, .378), np.ones(shape, bool),
                         metadata=dict(groundMaskRevision='fixture'))
        reviewed.calibration_labels = np.ones(shape, np.uint8)
        reviewed.ground_verdict = np.full(shape, 3, np.uint8)
        reviewed.reviewed_vertical_upper = np.full(shape, np.nan)
        reviewed.reviewed_vertical_upper[1, 1] = .74  # Existing bound takes precedence.
        reviewed.reviewed_optical_upper = np.full(shape, np.nan)
        review = {k: np.full(shape, .375) for k in ('registeredPerspective', 'registeredOrthographic',
                  'overheadFit', 'overheadHoldout', 'exteriorFit', 'exteriorHoldout')}
        review['inheritedUpperBound'] = np.zeros(shape, bool)
        review['exteriorHoldout'][0, 0] = .388
        review['registeredOrthographic'][0, 2] = np.nan
        review['overheadFit'][1, 4] = .65
        reviewed.surface[1, 6] = 1.1
        review['inheritedUpperBound'][1, 10] = True
        reviewed.ground[1, 14] = -.1  # Beyond the coarse survey's one-metre discrepancy.
        reviewed.ground_verdict[0, 16] = 8  # Connected ground without a direct adjudication.

        with tempfile.TemporaryDirectory() as tmp:
            atlas = SimpleNamespace(root=Path(tmp), atlas=dict(version='test'), signature='test')
            path = Path(tmp) / 'data/scene-ground-review/fixture/Scene3.npz'
            path.parent.mkdir(parents=True)
            np.savez(path, signature=base_signature(atlas, original), bounds=original.bounds, **review)
            refine_parked_columns(atlas, 'Scene3', original, reviewed)

        upper = reviewed.reviewed_vertical_upper
        np.testing.assert_allclose(upper[:, :2], [[.628, .628], [.628, .74]])
        self.assertTrue(np.isnan(upper[:, 2:]).all())
        self.assertTrue(np.isnan(reviewed.reviewed_optical_upper).all())
        self.assertEqual(reviewed.surface[0, 0], 1.)

    def test_vertical_upper_requires_corroboration_at_each_review_cell(self):
        # The native 1 m map covers two-by-two cells in the 0.5 m review.
        surface = np.full((2, 4), .188)
        surface[1, 3] = 4.
        original = World([0, 0, 4, 2], 1., surface, np.full_like(surface, .188),
                         np.ones(surface.shape, bool))
        shape = (4, 8)
        archive = {name: np.full(shape, value) for name, value in (
            ('ground', .188), ('top', 1.), ('registeredPerspective', .113),
            ('registeredOrthographic', .238), ('overheadHoldout', .188),
            ('exteriorFit', .188), ('exteriorHoldout', .188))}
        archive['labels'] = np.ones(shape, np.uint8)
        archive['inheritedUpperBound'] = np.zeros(shape, bool)
        archive['registeredOrthographic'][0, 1] = np.nan
        archive['exteriorHoldout'][0, 2] = 2.
        archive['labels'][0, 3:5] = [0, 2]
        archive['inheritedUpperBound'][0, 5] = True
        archive['top'][0, 6] = 1.25
        archive['overheadHoldout'][0, 7] = np.nan

        upper = reviewed_vertical_upper(archive, original)
        self.assertEqual(upper.shape, shape)
        self.assertAlmostEqual(upper[0, 0], .238 + .24)
        self.assertTrue(np.isnan(upper[0, 1:]).all())
        self.assertTrue(np.isnan(upper[2:, 6:]).all())
        self.assertAlmostEqual(upper[2, 5], .238 + .24)

        archive['top'][1, 1] = .28  # A credible 9 cm rise within the independent upper bound.
        original.surface[1, 2] = .39  # A low raised feature in the base survey.
        _, optical = _reviewed_upper_bounds(archive, original)
        self.assertAlmostEqual(optical[0, 0], .238 + .24)
        self.assertTrue(np.isnan(optical[0, 1:]).all())
        self.assertTrue(np.isnan(optical[1, 1]))
        self.assertTrue(np.isnan(optical[2:, 4:]).all())

        del archive['registeredPerspective']
        self.assertIsNone(reviewed_vertical_upper(archive, original))

    def test_higher_surface_does_not_confirm_hidden_ground_and_two_exterior_views_can(self):
        shape=(3,5)
        labels=np.zeros(shape,np.uint8);labels[:,0]=1;labels[1,4]=2
        ground=np.zeros(shape); top=np.full(shape,8.); top[:,0]=0.;top[1,3]=np.nan
        fit=np.zeros(shape);hold=fit.copy();left=np.full(shape,np.nan);right=left.copy()
        left[1,1:4]=.04;right[1,1:4]=.06
        fit[1,2]=hold[1,2]=2.;right[1,2]=1.
        v,_=adjudicate(labels,ground,top,top,top,np.full(shape,.1),fit,hold,left,right)
        self.assertEqual(v[1,1],3)
        self.assertEqual(ground[1,1],.04)
        self.assertEqual(top[1,1],8.)
        self.assertEqual(labels[1,2],0)
        self.assertEqual(labels[1,3],0)
        self.assertEqual(labels[1,4],2)
        self.assertTrue(np.all(labels[0,1:]==0))

    def test_mixed_prediction_block_retains_exact_verified_and_pending_membership(self):
        z=np.zeros((3,3));target=np.ones((3,3),bool);target[2,2]=False
        w=World([0,0,3,3],1,z,z,target)
        w.known[0,1]=w.known[2,1]=False
        cells=_cells(w,3)
        self.assertEqual([(c['known'],c['area']) for c in cells],[(True,6.),(False,2.)])
        masks=[]
        for cell in cells:
            mask=np.zeros_like(target)
            for row,start,end in np.array(cell['runs']).reshape(-1,3):mask[row,start:end]=True
            masks.append(mask)
        np.testing.assert_array_equal(masks[0],target&w.known)
        np.testing.assert_array_equal(masks[1],target&~w.known)

    def test_registered_flat_roof_cannot_borrow_ground_across_a_wall(self):
        labels=np.zeros((5,8),np.uint8);labels[:,0]=1;labels[:,4]=2
        ground=np.zeros(labels.shape);primary=ground.copy();ortho=ground.copy()
        verdict=np.full(labels.shape,7,np.uint8)
        new=review_open_ground(labels,ground,primary,ortho,verdict)
        self.assertTrue(new[:,1:4].all())
        self.assertFalse(new[:,4:].any())
        self.assertTrue((verdict[new]==8).all())


if __name__=='__main__':unittest.main()

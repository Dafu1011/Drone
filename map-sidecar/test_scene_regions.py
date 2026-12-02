import unittest
from scene_regions import REGIONS,scene_plan
from scene_exports import grid_bounds
class SceneTests(unittest.TestCase):
 def test_ned_mapping_and_subset(self):
  self.assertEqual(REGIONS[0]['bounds'],[-4224.6,6332.23,-4105.68,6430.7])
  parent=REGIONS[5]['bounds']
  for r in REGIONS[3:5]:
   b=r['bounds'];self.assertTrue(parent[0]<=b[0]<b[2]<=parent[2] and parent[1]<=b[1]<b[3]<=parent[3])
 def test_survey_covers_every_requested_scene_without_duplicate_subset_surveys(self):
  tiles=scene_plan();self.assertEqual(len(tiles),10)
  self.assertFalse(any(t['region'] in ['Scene4','Scene5'] for t in tiles))
  for region in REGIONS:
   x,y,X,Y=region['bounds']
   for ix in range(21):
    for iy in range(21):
     a,b=x+(X-x)*ix/20,y+(Y-y)*iy/20
     self.assertTrue(any(t['bounds'][0]<=a<=t['bounds'][2] and t['bounds'][1]<=b<=t['bounds'][3] for t in tiles))
 def test_export_grid_preserves_requested_bounds_without_upscaling(self):
  for region in REGIONS:
   b=region['bounds'];g=grid_bounds(b)
   self.assertTrue(g[0]<=b[0] and g[1]<=b[1] and g[2]>=b[2] and g[3]>=b[3])
   self.assertTrue(all(abs(v-w)<.100001 for v,w in zip(b,g)))
if __name__=='__main__':unittest.main()

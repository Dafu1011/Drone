import unittest
from district01 import REGION,district_plan

class DistrictTests(unittest.TestCase):
 def test_complete_nonoverlapping_core(self):
  tiles=district_plan();self.assertEqual(len(tiles),176)
  self.assertEqual(len({t['id'] for t in tiles}),176)
  area=0
  for t in tiles:
   x,y,X,Y=t['coreBounds'];area+=(X-x)*(Y-y)
   self.assertTrue(-6100<=x<X<=-2900 and 4900<=y<Y<=7000)
   self.assertEqual(t['resolution'],.1)
  self.assertEqual(area,6720000)
  for i,a in enumerate(tiles):
   x,y,X,Y=a['coreBounds']
   for b in tiles[i+1:]:
    u,v,U,V=b['coreBounds']
    self.assertFalse(min(X,U)>max(x,u) and min(Y,V)>max(y,v))

if __name__=='__main__':unittest.main()

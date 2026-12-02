import unittest
from district02 import REGION,district_plan
from district01 import district_plan as south_plan

class NorthTests(unittest.TestCase):
 def test_full_extent_and_unique_resume_ids(self):
  tiles=district_plan();self.assertEqual(len(tiles),416)
  self.assertEqual(len({t['id'] for t in tiles}),416)
  self.assertFalse({t['id'] for t in tiles}&{t['id'] for t in south_plan()})
  self.assertEqual(sum((t['coreBounds'][2]-t['coreBounds'][0])*(t['coreBounds'][3]-t['coreBounds'][1]) for t in tiles),16320000)
  for t in tiles:
   x,y,X,Y=t['coreBounds'];self.assertTrue(-6100<=x<X<=-2900 and 7000<=y<Y<=12100)
   self.assertEqual(t['region'],'District02');self.assertEqual(t['resolution'],.1)
  for i,a in enumerate(tiles):
   x,y,X,Y=a['coreBounds']
   for b in tiles[i+1:]:
    u,v,U,V=b['coreBounds'];self.assertFalse(min(X,U)>max(x,u) and min(Y,V)>max(y,v))

if __name__=='__main__':unittest.main()

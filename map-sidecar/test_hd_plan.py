import unittest,json
from pathlib import Path
from build_atlas import plan
class HDPlanTests(unittest.TestCase):
    def test_hd_tiles_cover_entire_city_and_use_finer_real_grid(self):
        inv=json.loads((Path(__file__).parent/'data'/'scene-inventory.json').read_text(encoding='utf8'))
        _,tiles=plan(inv);hd=[t for t in tiles if t['level']==2];old=[t for t in tiles if t['level']==1]
        self.assertEqual(len(hd),36)
        ultra=[t for t in tiles if t['level']==3]
        self.assertEqual(len(ultra),36)
        self.assertTrue(all(t['resolution']==0.5 for t in ultra))
        self.assertEqual([t['bounds'] for t in hd],[t['bounds'] for t in ultra])
        self.assertTrue(all(t['resolution']==1 and t['altitude']==1000 for t in hd))
        b=[min(t['bounds'][i] for t in old) if i<2 else max(t['bounds'][i] for t in old) for i in range(4)]
        for x in range(b[0],b[2],100):
            for y in range(b[1],b[3],100):
                self.assertTrue(any(t['bounds'][0]<=x<t['bounds'][2] and t['bounds'][1]<=y<t['bounds'][3] for t in hd),(x,y))
if __name__=='__main__':unittest.main()

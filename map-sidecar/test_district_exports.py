import unittest,tempfile,json,zipfile
from pathlib import Path
import numpy as np
from PIL import Image
from district_exports import export_district

class ExportTests(unittest.TestCase):
 def test_north_coordinates_and_region_filter(self):
  with tempfile.TemporaryDirectory() as temp:
   folder=Path(temp);region={'id':'District02','bounds':[10,20,11,21]}
   tile={'id':'north','kind':'district-detail','region':'District02','status':'captured','bounds':[10,20,11,21],'coreBounds':[10,20,11,21],'resolution':.1}
   (folder/'manifest.json').write_text(json.dumps({'version':'test','tiles':[tile,{**tile,'id':'south','region':'District01'}]}))
   z=np.ones((10,10),np.float32);z[0,0]=np.nan
   np.savez_compressed(folder/'north-dsm.npz',elevation=z)
   pixels=np.full((10,10,4),255,np.uint8);pixels[:,:,:3]=[20,50,100];pixels[0,0,3]=0
   for layer in ['rgb','height','difficulty']:Image.fromarray(pixels).save(folder/('north-'+layer+'.png'))
   export_district(folder,region)
   m=json.loads((folder/'district02/index.json').read_text())
   self.assertEqual(len(m['tiles']),1);self.assertEqual(m['coreAreaMeters2'],1)
   self.assertEqual(m['equivalentFullRasterSize'],[10,10]);self.assertAlmostEqual(m['primaryCoreValidFraction'],.99)
   with Image.open(folder/'district02/rgb-overview-0.5m.png') as im:self.assertEqual(im.size,(2,2));self.assertEqual(im.getpixel((1,1)),(20,50,100))
   with zipfile.ZipFile(folder/'district02.zip') as z:self.assertIsNone(z.testzip());self.assertIn('tiles/north-rgb.png',z.namelist())

if __name__=='__main__':unittest.main()

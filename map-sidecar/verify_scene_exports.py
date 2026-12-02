import json, zipfile
from pathlib import Path
from PIL import Image
import numpy as np

folder=Path(__file__).parent/'data/atlases/atlas-7ddafcd9dbd1-v7'
m=json.loads((folder/'manifest.json').read_text(encoding='utf8'))
tiles=[t for t in m['tiles'] if t.get('kind')=='scene-detail']
assert len(tiles)==10 and all(t['status']=='captured' for t in tiles)
assert all(t['captureWidth']==4096 and t['nominalGroundPixelMeters']<=.101 for t in tiles)
index=json.loads((folder/'scenes/index.json').read_text(encoding='utf8'))
assert len(index)==6
for s in index:
    p=folder/'scenes'/s['id']
    with Image.open(str(p)+'-rgb.png') as im:
        assert im.size==(s['width'],s['height']); im.verify()
    z=np.load(str(p)+'-dsm.npz')['elevation']
    mask=np.asarray(Image.open(str(p)+'-valid-mask.png'))>0
    assert np.array_equal(mask,np.isfinite(z))
    assert abs(mask.mean()-s['validFraction'])<1e-9
    assert s['resolution']==.1 and not s['coarseFallbackInExport']
    print(s['id'],s['width'],s['height'],round(100*mask.mean(),2))
with zipfile.ZipFile(folder/'scenes.zip') as z:
    assert len(z.namelist())==37 and z.testzip() is None
print('PASS: 10 genuine 4096 captures, 6 aligned exports, 37 archive entries')

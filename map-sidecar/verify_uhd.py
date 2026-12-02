import json,zipfile
from pathlib import Path
from PIL import Image
Image.MAX_IMAGE_PIXELS=100_000_000
root=Path(__file__).parent/'data';m=json.loads((root/'atlas-current.json').read_text(encoding='utf8'));folder=root/'atlases'/m['version']
assert m['status']=='surveyed' and len(m['tiles'])==135
hd=[t for t in m['tiles'] if t['level']==3]
assert len(hd)==36 and all(t['resolution']==.5 and t['captureWidth']==4096 and t['captureHeight']==4096 for t in hd)
with zipfile.ZipFile(folder/'atlas.zip') as z:
 assert z.testzip() is None
 assert len(z.namelist())==682
for name in ['city-rgb.png','city-height.png','city-difficulty.png']:assert Image.open(folder/name).size==(6400,14400)
result={'version':m['version'],'tiles':len(m['tiles']),'ultraTiles':len(hd),'ultraGridMeters':.5,'captureSize':[4096,4096],'cityImageSize':[6400,14400],'archiveBytes':(folder/'atlas.zip').stat().st_size,'archiveIntegrity':'passed'}
(root/'uhd-validation.json').write_text(json.dumps(result,indent=2),encoding='utf8');print(result)

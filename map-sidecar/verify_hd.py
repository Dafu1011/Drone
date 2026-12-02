import json,zipfile
from pathlib import Path
from PIL import Image
root=Path(__file__).parent/'data';m=json.loads((root/'atlas-current.json').read_text(encoding='utf8'));folder=root/'atlases'/m['version']
assert m['status']=='surveyed' and len(m['tiles'])==99
hd=[t for t in m['tiles'] if t['level']==2];assert len(hd)==36 and all(t['resolution']==1 for t in hd)
with zipfile.ZipFile(folder/'atlas.zip') as z:
 assert z.testzip() is None
 assert len(z.namelist())==502
for name in ['city-rgb.png','city-height.png','city-difficulty.png']:assert Image.open(folder/name).size==(3200,7200)
result={'version':m['version'],'tiles':len(m['tiles']),'hdTiles':len(hd),'hdGridMeters':1,'cityImageSize':[3200,7200],'archiveBytes':(folder/'atlas.zip').stat().st_size,'archiveIntegrity':'passed'}
(root/'hd-validation.json').write_text(json.dumps(result,indent=2),encoding='utf8');print(result)

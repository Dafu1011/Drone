import json,shutil
import numpy as np
from pathlib import Path
root=Path(__file__).parent/'data'/'atlases';old=root/'atlas-7ddafcd9dbd1-v1';new=root/'atlas-7ddafcd9dbd1-v2';new.mkdir(exist_ok=True)
m=json.loads((old/'manifest.json').read_text(encoding='utf8'));m['version']=new.name;m['status']='building';m['tiles']=[t for t in m['tiles'] if t['level']==0]
for t in m['tiles']:
    for suffix in ['rgb.png','height.png','difficulty.png','dsm.npz']:shutil.copy2(old/(t['id']+'-'+suffix),new/(t['id']+'-'+suffix))
    np.load(new/(t['id']+'-dsm.npz'))['elevation'].astype('<f4').tofile(new/(t['id']+'-dsm.f32'))
(new/'manifest.json').write_text(json.dumps(m,ensure_ascii=False),encoding='utf8')

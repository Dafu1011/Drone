"""Derived 0.25 m display tiles, preserving original 0.1 m source data."""
import json,time
from pathlib import Path
from PIL import Image
from build_atlas import atomic
ROOT=Path(__file__).parent/'data'
m=json.loads((ROOT/'atlas-current.json').read_text(encoding='utf8'));folder=ROOT/'atlases'/m['version']
tiles=[t for t in m['tiles'] if t.get('kind')=='district-detail' and t.get('status')=='captured']
for i,t in enumerate(tiles):
 ident=t['id']+'-display';x,y,X,Y=t['bounds'];size=(round((X-x)/.25),round((Y-y)/.25))
 for layer in ['rgb','height','difficulty']:
  dest=folder/(ident+'-'+layer+'.png')
  if not dest.exists():
   with Image.open(folder/(t['id']+'-'+layer+'.png')) as im:
    im.resize(size,Image.Resampling.LANCZOS if layer=='rgb' else Image.Resampling.NEAREST).save(dest)
 display={**t,'id':ident,'kind':'display-detail','level':5.5,'resolution':.25,'derivedFromResolution':.1}
 m['tiles']=[v for v in m['tiles'] if v['id']!=ident]+[display]
 if (i+1)%16==0 or i+1==len(tiles):
  atomic(folder/'manifest.json',m);atomic(ROOT/'atlas-current.json',m);print(i+1,'/',len(tiles),flush=True)
print('DISPLAY COMPLETE',flush=True)

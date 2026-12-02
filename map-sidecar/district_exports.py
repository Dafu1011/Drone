"""Portable tiled 0.1 m district map; overview is explicitly lower resolution."""
import json,os,zipfile
from pathlib import Path
import numpy as np
from PIL import Image
from district01 import REGION

def export_district(folder,region=None):
 region=region or REGION
 slug=region['id'].lower();bx,by,bX,bY=region['bounds']
 width,height=round((bX-bx)/.5),round((bY-by)/.5)
 folder=Path(folder);m=json.loads((folder/'manifest.json').read_text(encoding='utf8'))
 tiles=[t for t in m['tiles'] if t.get('kind')=='district-detail' and t.get('region')==region['id'] and t.get('status')=='captured']
 out=folder/slug;out.mkdir(exist_ok=True)
 canvases={layer:Image.new('RGB',(width,height),(224,231,230)) for layer in ['rgb','height','difficulty']}
 index=[];valid_count=0;total_count=0
 for t in tiles:
  x,y,X,Y=t['bounds'];cx,cy,cX,cY=t['coreBounds'];r=t['resolution']
  col,row=round((cx-x)/r),round((Y-cY)/r);W,H=round((cX-cx)/r),round((cY-cy)/r)
  z=np.load(folder/(t['id']+'-dsm.npz'))['elevation'];mask=np.isfinite(z)
  valid=int(mask[row:row+H,col:col+W].sum());valid_count+=valid;total_count+=W*H
  Image.fromarray((mask*255).astype('uint8')).save(out/(t['id']+'-valid-mask.png'))
  index.append({**t,'coreValidPixels':valid,'coreTotalPixels':W*H})
  for layer,canvas in canvases.items():
   with Image.open(folder/(t['id']+'-'+layer+'.png')) as im:
    im=im.convert('RGBA').crop((col,row,col+W,row+H)).resize((round((cX-cx)/.5),round((cY-cy)/.5)),Image.Resampling.NEAREST)
    canvas.paste(im,(round((cx-bx)/.5),round((bY-cY)/.5)),im)
 for layer,canvas in canvases.items():canvas.save(out/(layer+'-overview-0.5m.png'))
 metadata={'region':region,'resolution':.1,'coordinateSystem':'ENU_METERS','pixelOrigin':'north-west',
  'equivalentFullRasterSize':[width*5,height*5],'overviewResolution':.5,'tiles':index,
  'coverageMethod':'nonoverlapping primary tile cores; neighboring overlap may supply additional valid samples in the web map',
  'primaryCoreValidFraction':valid_count/total_count if total_count else 0,
  'coreAreaMeters2':total_count*.01,'expectedAreaMeters2':(bX-bx)*(bY-by),
  'heightMeaning':'surface elevation above AirSim origin, not building height',
  'unknown':'transparent pixels or black mask; never filled with coarse imagery',
  'sourceAtlas':m['version']}
 (out/'index.json').write_text(json.dumps(metadata,ensure_ascii=False,indent=2),encoding='utf8')
 (out/'README.txt').write_text('Original NED bounds and district identity are recorded in index.json.\nFull-resolution data is stored as georeferenced 0.1 m tiles, not an upscaled overview.\nindex.json records bounds, camera sampling and validity. Images are north-up.\n*-overview-0.5m.png are overview images only.\nMasks: white=valid sample, black=unknown. DSM NPZ: elevation array, NaN=unknown.\n',encoding='utf8')
 tmp=folder/(slug+'.zip.tmp')
 with zipfile.ZipFile(tmp,'w',zipfile.ZIP_STORED,allowZip64=True) as archive:
  for p in out.iterdir():archive.write(p,slug+'/'+p.name)
  for t in tiles:
   for suffix in ['rgb.png','height.png','difficulty.png','dsm.npz']:
    p=folder/(t['id']+'-'+suffix);archive.write(p,'tiles/'+p.name)
 os.replace(tmp,folder/(slug+'.zip'))
 print('DISTRICT EXPORT',len(tiles),metadata['primaryCoreValidFraction'],flush=True)
 return list(out.iterdir())

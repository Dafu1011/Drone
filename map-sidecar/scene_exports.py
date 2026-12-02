"""Export each requested scene using only genuine 0.1 m samples, with an explicit unknown mask."""
import json,math
from pathlib import Path
import numpy as np
from PIL import Image
from scene_regions import REGIONS

def grid_bounds(b,r=.1):
 return [math.floor(b[0]/r+1e-7)*r,math.floor(b[1]/r+1e-7)*r,math.ceil(b[2]/r-1e-7)*r,math.ceil(b[3]/r-1e-7)*r]

def export_scenes(folder):
 folder=Path(folder);m=json.loads((folder/'manifest.json').read_text(encoding='utf8'));out=folder/'scenes';out.mkdir(exist_ok=True);files=[];summary=[]
 for region in REGIONS:
  b=grid_bounds(region['bounds']);x,y,X,Y=b;r=.1;W,H=round((X-x)/r),round((Y-y)/r)
  elevation=np.full((H,W),np.nan,np.float32);layers={layer:np.full((H,W,3),[224,231,230],np.uint8) for layer in ['rgb','height','difficulty']};sources=[]
  for t in m['tiles']:
   if t.get('kind')!='scene-detail' or t.get('status')!='captured':continue
   tx,ty,tX,tY=t['bounds'];cx,cy,cX,cY=max(x,tx),max(y,ty),min(X,tX),min(Y,tY)
   if cX<=cx or cY<=cy:continue
   source=np.load(folder/(t['id']+'-dsm.npz'))['elevation']
   sr,sc=round((tY-cY)/r),round((cx-tx)/r);dr,dc=round((Y-cY)/r),round((cx-x)/r);hh,ww=round((cY-cy)/r),round((cX-cx)/r)
   z=source[sr:sr+hh,sc:sc+ww];dest=elevation[dr:dr+hh,dc:dc+ww];take=np.isfinite(z)&(~np.isfinite(dest)|(z>dest));dest[take]=z[take]
   for layer in layers:
    a=np.array(Image.open(folder/(t['id']+'-'+layer+'.png')).convert('RGB'))[sr:sr+hh,sc:sc+ww]
    layers[layer][dr:dr+hh,dc:dc+ww][take]=a[take]
   sources.append(t['id'])
  valid=np.isfinite(elevation)
  for layer,img in layers.items():
   p=out/(region['id']+'-'+layer+'.png');Image.fromarray(img).save(p);files.append(p)
  p=out/(region['id']+'-valid-mask.png');Image.fromarray((valid*255).astype(np.uint8)).save(p);files.append(p)
  p=out/(region['id']+'-dsm.npz');np.savez_compressed(p,elevation=elevation);files.append(p)
  meta={**region,'rasterBoundsENU':b,'coordinateSystem':'ENU_METERS','resolution':r,'width':W,'height':H,'pixelOrigin':'north-west; pixel centers offset by half a cell','validFraction':float(valid.mean()),'unknownPixels':int((~valid).sum()),'heightMeaning':'surface elevation above AirSim origin, not building height','sources':sources,'sourceAtlas':m['version'],'rgbUnknownColor':[224,231,230],'coarseFallbackInExport':False}
  p=out/(region['id']+'-metadata.json');p.write_text(json.dumps(meta,ensure_ascii=False,indent=2),encoding='utf8');files.append(p);summary.append(meta)
 p=out/'index.json';p.write_text(json.dumps(summary,ensure_ascii=False,indent=2),encoding='utf8');files.append(p)
 print('SCENE EXPORTS',[(v['id'],v['width'],v['height'],round(v['validFraction'],4)) for v in summary],flush=True)
 return files

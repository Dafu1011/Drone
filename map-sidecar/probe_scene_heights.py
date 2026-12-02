import json,math,numpy as np
from pathlib import Path
root=Path('map-sidecar/data/atlases/atlas-7ddafcd9dbd1-v5');m=json.loads((root/'manifest.json').read_text())
rois={'Scene1':[-4224.60,6332.23,-4105.68,6430.70],'Scene2':[-5410,6710,-5250,6780],'Scene3':[-3873.92,5918.42,-3513.54,6256],'Scene4':[-3708.4,7690.95,-3507,7848.07],'Scene5':[-3575.92,7501.41,-3527.44,7676.11],'Scene6':[-3708.4,7501.41,-3507,7848.07]}
for name,b in rois.items():
 vals=[]
 for t in m['tiles']:
  if t['level']!=3:continue
  x,y,X,Y=t['bounds'];cx,cy,cX,cY=max(x,b[0]),max(y,b[1]),min(X,b[2]),min(Y,b[3]);r=t['resolution']
  if cX<=cx or cY<=cy:continue
  d=np.load(root/(t['id']+'-dsm.npz'))['elevation'];a=d[max(0,math.floor((Y-cY)/r)):math.ceil((Y-cy)/r),max(0,math.floor((cx-x)/r)):math.ceil((cX-x)/r)]
  a=a[np.isfinite(a)];vals.extend(a.tolist())
 print(name,b,'maxZ',max(vals) if vals else None,'valid samples',len(vals))

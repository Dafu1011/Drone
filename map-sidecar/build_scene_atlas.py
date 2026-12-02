"""Real narrow-FOV RGBD survey of the six user-specified NED rectangles."""
import fast_rpc
import argparse,json,time,math,socket,io,shutil
from pathlib import Path
import numpy as np
from PIL import Image
import airsim
from build_atlas import atomic,raster
from scene_identity import scene_identity
from scene_regions import REGIONS,scene_plan
ROOT=Path(__file__).parent;DATA=ROOT/'data'

def main():
 p=argparse.ArgumentParser();p.add_argument('--port',type=int,default=41454);p.add_argument('--expected-fingerprint',required=True);p.add_argument('--district01',action='store_true');p.add_argument('--district02',action='store_true');a=p.parse_args()
 from district01 import REGION as SOUTH,district_plan
 REGION=SOUTH
 if a.district02:
  from district02 import REGION,district_plan
 district=a.district01 or a.district02
 plan=district_plan() if district else scene_plan()
 scope=REGION['id'] if district else 'Scene1-Scene6'
 kind='district-detail' if district else 'scene-detail'
 if a.port!=41454:raise RuntimeError('Only dedicated survey port 41454 is allowed')
 lock=socket.socket();lock.bind(('127.0.0.1',8767));lock.listen(1)
 job={'status':'connecting','scope':scope,'done':0,'total':len(plan),'targetResolution':.1}
 def status(**kw):job.update(kw,updatedAt=int(time.time()*1000));atomic(DATA/'atlas-job.json',job)
 status()
 for _ in range(120):
  try:
   c=airsim.VehicleClient(port=a.port,timeout_value=5)
   if c.ping():break
  except Exception:time.sleep(2)
 else:raise RuntimeError('Survey simulator unavailable')
 c=airsim.VehicleClient(port=a.port,timeout_value=90)
 settings=json.loads(c.getSettingsString())
 if settings.get('SimMode')!='ComputerVision' or settings.get('ApiServerPort')!=41454:raise RuntimeError('Wrong simulator')
 fingerprint=scene_identity(c)
 if fingerprint!=a.expected_fingerprint:raise RuntimeError('Scene fingerprint mismatch')
 initial_fov=float(c.simGetCameraInfo('0').fov)
 c.simSetCameraFov('0',math.degrees(2*math.atan(200/1500)))
 if abs(float(c.simGetCameraInfo('0').fov)-math.degrees(2*math.atan(200/1500)))>.01:raise RuntimeError('Camera FOV command was not applied')
 version='atlas-'+fingerprint[:12]+('-v9' if a.district02 else '-v8' if a.district01 else '-v7');folder=DATA/'atlases'/version;folder.mkdir(parents=True,exist_ok=True)
 manifest=folder/'manifest.json'
 if manifest.exists():m=json.loads(manifest.read_text(encoding='utf8'))
 else:
  base=DATA/'atlases'/('atlas-'+fingerprint[:12]+('-v8' if a.district02 else '-v7' if a.district01 else '-v5'));m=json.loads((base/'manifest.json').read_text(encoding='utf8'))
  if m['fingerprint']!=fingerprint:raise RuntimeError('Base map mismatch')
  for t in m['tiles']:
   for suffix in ['rgb.png','height.png','difficulty.png','dsm.npz','dsm.f32']:
    src=base/(t['id']+'-'+suffix)
    if src.exists():shutil.copy2(src,folder/src.name)
    elif t.get('kind') not in ['district-overview','display-detail']:raise RuntimeError('Missing base tile '+str(src))
  m.update(version=version,createdAt=int(time.time()*1000));m.pop('completedAt',None)
 m.update(status='building',regions=REGIONS+([SOUTH,REGION] if a.district02 else [REGION] if district else []),detailScope=scope,detailResolution=.1,regionSource='user supplied original NED bounds; districts are geographic partitions; scenes are task point bounding boxes')
 tiles=plan;done={t['id'] for t in m['tiles'] if t.get('kind')==kind and t.get('status')=='captured' and (not district or t.get('region')==scope)}
 def checkpoint():
  m['detailProgress']={'done':len(done),'total':len(tiles),'resolution':.1};atomic(manifest,m);atomic(DATA/'atlas-current.json',m)
 checkpoint();status(status='building',done=len(done),version=version)
 initial=c.simGetVehiclePose()
 try:
  for t in tiles:
   if t['id'] in done:continue
   x,y,X,Y=t['bounds'];east,north=(x+X)/2,(y+Y)/2
   try:
    c.simSetVehiclePose(airsim.Pose(airsim.Vector3r(north,east,-t['altitude']),airsim.to_quaternion(-math.pi/2,0,0)),True);time.sleep(1)
    # Warm-up frame without allocating a second huge Python float array.
    c.simGetImages([airsim.ImageRequest('0',0,False,False)])
    print('CAPTURE',t['id'],flush=True)
    rgb,dep=c.simGetImages([airsim.ImageRequest('0',0,False,True),airsim.ImageRequest('0',1,True,False)])
    if (dep.width,dep.height)!=(4096,4096):raise RuntimeError('Expected actual 4096 x 4096 capture')
    cp=dep.camera_position
    if max(abs(cp.x_val-north),abs(cp.y_val-east),abs(cp.z_val+t['altitude']))>1:raise RuntimeError('Camera pose mismatch')
    fov=float(c.simGetCameraInfo('0').fov)
    gsd=2*t['altitude']*math.tan(math.radians(fov)/2)/dep.width
    if gsd>.101:raise RuntimeError('Camera footprint too large for true 0.1 m sampling')
    raw=bytes(rgb.image_data_uint8);color=np.array(Image.open(io.BytesIO(raw)).convert('RGB'))
    if color.shape[:2]!=(dep.height,dep.width):raise RuntimeError('RGB/depth dimensions mismatch')
    dsm,rgba,height,difficulty,valid=raster(dep,color,fov,t['bounds'],.1)
    if valid==0:raise RuntimeError('No valid surfaces')
    for layer,img in [('rgb',rgba),('height',height),('difficulty',difficulty)]:Image.fromarray(img).save(folder/(t['id']+'-'+layer+'.png'))
    if district:
     overview={**t,'id':t['id']+'-overview','kind':'district-overview','resolution':1,'level':4.5,'status':'captured','derivedFromResolution':.1}
     for layer,img in [('rgb',rgba),('height',height),('difficulty',difficulty)]:
      Image.fromarray(img).resize((round(X-x),round(Y-y)),Image.Resampling.NEAREST).save(folder/(overview['id']+'-'+layer+'.png'))
     m['tiles']=[v for v in m['tiles'] if v['id']!=overview['id']]+[overview]
    (folder/(t['id']+'-camera.png')).write_bytes(raw)
    np.savez_compressed(folder/(t['id']+'-dsm.npz'),elevation=dsm);dsm.astype('<f4').tofile(folder/(t['id']+'-dsm.f32'))
    t.update(status='captured',validFraction=valid,capturedAt=int(time.time()*1000),captureWidth=dep.width,captureHeight=dep.height,fov=fov,nominalGroundPixelMeters=gsd,cameraNED=[cp.x_val,cp.y_val,cp.z_val])
    m['tiles']=[v for v in m['tiles'] if v['id']!=t['id']]+[t];done.add(t['id']);print('TILE',len(done),'/',len(tiles),t['id'],'valid',round(valid,3),flush=True)
   except Exception as exc:
    t.update(status='failed',error=str(exc));m['tiles']=[v for v in m['tiles'] if v['id']!=t['id']]+[t];print('FAILED',t['id'],str(exc),flush=True)
   checkpoint();status(done=len(done),lastTile=t['id'])
  m['status']='surveyed' if len(done)==len(tiles) else 'partial';m['completedAt']=int(time.time()*1000);checkpoint();status(status='packing')
  from pack_atlas import pack
  print('ARCHIVE',pack(version),flush=True);status(status=m['status'])
 finally:
  c.simSetVehiclePose(initial,True)
  c.simSetCameraFov('0',initial_fov)
if __name__=='__main__':
 try:main()
 except Exception as exc:
  atomic(DATA/'atlas-job.json',{'status':'failed','error':str(exc),'updatedAt':int(time.time()*1000)});raise

"""Offline atlas survey in a separate ComputerVision simulator. Never uses task vehicle port."""
import fast_rpc
import argparse,json,time,math,socket,hashlib,io,os
from pathlib import Path
import numpy as np
from PIL import Image
from mapping import rotation
from scene_identity import scene_identity
ROOT=Path(__file__).resolve().parent
DATA=ROOT/'data'
def atomic(path,obj):
    temp=path.with_suffix('.tmp');temp.write_text(json.dumps(obj,ensure_ascii=False),encoding='utf8');os.replace(temp,path)
def plan(inventory):
    pts=inventory['objects'];east=[p['east'] for p in pts];north=[p['north'] for p in pts]
    bounds=[math.floor((min(east)-500)/1000)*1000,math.floor((min(north)-500)/1000)*1000,math.ceil((max(east)+500)/1000)*1000,math.ceil((max(north)+500)/1000)*1000]
    tiles=[];size=8000
    for x in range(bounds[0],bounds[2],size):
        for y in range(bounds[1],bounds[3],size):
            tiles.append(dict(id=f'overview-{x}-{y}',bounds=[x,y,min(x+size,bounds[2]),min(y+size,bounds[3])],resolution=32,altitude=7000,level=0))
    centers=set((math.floor(p['east']/1000)*1000,math.floor(p['north']/1000)*1000) for p in pts if p['name'].startswith(('StaticMeshActor','CBD','JZ','Actor','GUOSHOU')) and abs(p['east'])+abs(p['north'])>1)
    if not centers:raise RuntimeError('No main city anchors')
    minx,maxx=min(x for x,y in centers),max(x for x,y in centers);miny,maxy=min(y for x,y in centers),max(y for x,y in centers)
    if ((maxx-minx)//1000+1)*((maxy-miny)//1000+1)>400:raise RuntimeError('Main city survey envelope exceeds 400 tiles; review scene extent')
    centers={(x,y) for x in range(minx,maxx+1,1000) for y in range(miny,maxy+1,1000)}
    for x,y in sorted(centers):tiles.append(dict(id=f'detail-{x}-{y}',bounds=[x-100,y-100,x+1100,y+1100],resolution=4,altitude=1400,level=1))
    # HD survey: independent closer captures, 1 m cells, overlapping 800 m blocks.
    bx,by,bX,bY=minx-100,miny-100,maxx+1100,maxy+1100
    for x in range(bx,bX,800):
        for y in range(by,bY,800):
            tiles.append(dict(id=f'hd-{x}-{y}',bounds=[max(bx,x-100),max(by,y-100),min(bX,x+900),min(bY,y+900)],resolution=1,altitude=1000,level=2))
    for tile in list(tiles):
        if tile['level']==2:tiles.append({**tile,'id':tile['id'].replace('hd-','uhd-',1),'resolution':0.5,'level':3})
    # Detailed city first gives useful map while the distant auxiliary scene range is captured.
    return bounds,sorted(tiles,key=lambda t:-t['level'])
def raster(dep,rgb,fov,bounds,resolution):
    h,w=dep.height,dep.width;depth=np.asarray(dep.image_data_float,dtype=np.float32).reshape(h,w)
    x0,y0,x1,y1=bounds;W=math.ceil((x1-x0)/resolution);H=math.ceil((y1-y0)/resolution)
    dsm=np.full(H*W,-np.inf,np.float32);colors=np.zeros((H*W,4),np.uint8)
    q=dep.camera_orientation;p=dep.camera_position;R=rotation([q.x_val,q.y_val,q.z_val,q.w_val]);f=w/(2*math.tan(math.radians(fov)/2))
    # Process rows in chunks to avoid large point-cloud allocations.
    for row in range(0,h,64):
        yy,xx=np.mgrid[row:min(h,row+64),0:w];z=depth[row:row+64]
        local=np.stack([z,(xx-(w-1)/2)*z/f,(yy-(h-1)/2)*z/f],-1)
        good=np.isfinite(local).all(-1)&(z>.1)&(z<50000)
        world=local[good]@R.T+np.array([p.x_val,p.y_val,p.z_val]);ex=world[:,1];ny=world[:,0];up=-world[:,2]
        col=np.floor((ex-x0)/resolution).astype(int);rr=np.floor((y1-ny)/resolution).astype(int)
        valid=(col>=0)&(col<W)&(rr>=0)&(rr<H)&np.isfinite(up)
        ids=rr[valid]*W+col[valid];values=up[valid];pixel=rgb[row:row+64][good][valid]
        # Select highest sample within each cell for a DSM, never claim it is bare terrain.
        order=np.lexsort((values,ids));ids=ids[order];values=values[order];pixel=pixel[order]
        last=np.r_[ids[1:]!=ids[:-1],True] if len(ids) else np.array([],bool)
        ids=ids[last];values=values[last];pixel=pixel[last];take=values>dsm[ids]
        dsm[ids[take]]=values[take];colors[ids[take],:3]=pixel[take];colors[ids[take],3]=255
    dsm=dsm.reshape(H,W);rgba=colors.reshape(H,W,4);valid=np.isfinite(dsm)
    dsm[~valid]=np.nan
    palette=np.array([[185,230,163],[112,190,115],[180,204,85],[235,197,75],[223,133,57],[165,45,52]],np.uint8)
    height=np.zeros_like(rgba);height[:,:,:3]=palette[np.searchsorted([10,20,40,60,100],np.nan_to_num(dsm,nan=0),side='right')];height[:,:,3]=valid*255
    # Geometry complexity uses local DSM range; no semantic detection claim.
    from scipy.ndimage import maximum_filter,minimum_filter
    maximum=maximum_filter(np.nan_to_num(dsm,nan=-1e6),size=max(3,round(20/resolution)|1));minimum=minimum_filter(np.nan_to_num(dsm,nan=1e6),size=max(3,round(20/resolution)|1))
    level=np.clip((maximum-minimum)/4+1,1,10);shade=(235-level*15).astype(np.uint8)
    difficulty=np.zeros_like(rgba);difficulty[:,:,:3]=np.stack([shade,shade*.8,np.minimum(255,shade+25)],-1).astype(np.uint8);difficulty[:,:,3]=valid*255
    return dsm,rgba,height,difficulty,float(valid.mean())
def main():
    a=argparse.ArgumentParser();a.add_argument('--port',type=int,default=41454);a.add_argument('--scene-id',default='embodiedcity-local-ned-v1');a.add_argument('--expected-fingerprint');args=a.parse_args()
    if args.port in (41451,41452,41453):raise SystemExit('Use dedicated survey port 41454; do not move task vehicles')
    lock=socket.socket();lock.bind(('127.0.0.1',8767));lock.listen(1)
    import airsim
    job={'status':'connecting','done':0,'total':0,'updatedAt':int(time.time()*1000)}
    def status(**kw):job.update(kw,updatedAt=int(time.time()*1000));atomic(DATA/'atlas-job.json',job)
    status()
    c=None
    for attempt in range(120):
        try:
            c=airsim.VehicleClient(port=args.port,timeout_value=10)
            if c.ping():break
        except Exception:time.sleep(2)
    else:raise RuntimeError('Dedicated survey simulator unavailable')
    c=airsim.VehicleClient(port=args.port,timeout_value=90)
    # Require explicit ComputerVision mode and dedicated port before moving anything.
    settings=json.loads(c.getSettingsString())
    if settings.get('SimMode')!='ComputerVision' or settings.get('ApiServerPort')!=args.port:raise RuntimeError('Wrong simulator mode or port')
    fingerprint=scene_identity(c)
    if args.expected_fingerprint and fingerprint!=args.expected_fingerprint:raise RuntimeError('Survey scene does not match the connected task scene')
    inv=json.loads((DATA/'scene-inventory.json').read_text(encoding='utf8'))
    if inv.get('sceneFingerprint')!=fingerprint:raise RuntimeError('Inventory does not match survey scene; regenerate inventory')
    bounds,tiles=plan(inv);version='atlas-'+fingerprint[:12]+'-v5';folder=DATA/'atlases'/version;folder.mkdir(parents=True,exist_ok=True)
    manifest={'schema':1,'version':version,'sceneId':args.scene_id,'fingerprint':fingerprint,'coordinateSystem':'ENU_METERS','bounds':bounds,'status':'building','tiles':[],'buildings':[],'source':'independent simulator RGBD survey','scope':'object-pivot extent + 500m margin, not certified full geometry bounds','heightMeaning':'surface elevation above AirSim origin, not verified building height','semanticStatus':'unavailable','createdAt':int(time.time()*1000)}
    old=folder/'manifest.json'
    if old.exists():manifest=json.loads(old.read_text(encoding='utf8'));manifest['status']='building'
    done={t['id'] for t in manifest['tiles'] if t.get('status')=='captured'}
    status(status='building',version=version,total=len(tiles),done=len(done))
    initial=c.simGetVehiclePose()
    try:
        for tile in tiles:
            if tile['id'] in done:continue
            x0,y0,x1,y1=tile['bounds'];x=(x0+x1)/2;y=(y0+y1)/2
            try:
                c.simSetVehiclePose(airsim.Pose(airsim.Vector3r(y,x,-tile['altitude']),airsim.to_quaternion(-math.pi/2,0,0)),True)
                time.sleep(1)
                # Two frames allow render streaming to settle; camera pose from response is authoritative.
                c.simGetImages([airsim.ImageRequest('0',1,True,False)])
                print('CAPTURE',tile['id'],flush=True)
                rgb,dep=c.simGetImages([airsim.ImageRequest('0',0,False,True),airsim.ImageRequest('0',1,True,False)])
                if min(rgb.width,dep.width)<=0:raise RuntimeError('Empty image')
                cp=dep.camera_position
                if max(abs(cp.x_val-y),abs(cp.y_val-x),abs(cp.z_val+tile['altitude']))>1:raise RuntimeError('Camera pose did not reach survey position')
                color=np.array(Image.open(io.BytesIO(bytes(rgb.image_data_uint8))).convert('RGB'))
                if color.shape[:2]!=(dep.height,dep.width):raise RuntimeError('Image/depth size mismatch')
                fov=float(c.simGetCameraInfo('0').fov)
                print('RASTER',tile['id'],dep.width,dep.height,flush=True)
                dsm,rgba,height,difficulty,valid=raster(dep,color,fov,tile['bounds'],tile['resolution'])
                if valid==0:raise RuntimeError('No valid surface samples in tile')
                for name,img in [('rgb',rgba),('height',height),('difficulty',difficulty)]:Image.fromarray(img).save(folder/(tile['id']+'-'+name+'.png'))
                np.savez_compressed(folder/(tile['id']+'-dsm.npz'),elevation=dsm)
                dsm.astype('<f4').tofile(folder/(tile['id']+'-dsm.f32'))
                tile.update(status='captured',captureWidth=dep.width,captureHeight=dep.height,validFraction=valid,capturedAt=int(time.time()*1000))
                manifest['tiles']=[t for t in manifest['tiles'] if t['id']!=tile['id']]+[tile];done.add(tile['id'])
                print('TILE',len(done),'/',len(tiles),tile['id'],'valid',round(valid,3),flush=True)
            except Exception as exc:
                tile.update(status='failed',error=str(exc));manifest['tiles']=[t for t in manifest['tiles'] if t['id']!=tile['id']]+[tile];print('FAILED',tile['id'],exc,flush=True)
            atomic(folder/'manifest.json',manifest);atomic(DATA/'atlas-current.json',manifest)
            status(done=len(done),lastTile=tile['id'])
        manifest['status']='surveyed' if len(done)==len(tiles) else 'partial';manifest['completedAt']=int(time.time()*1000)
        atomic(folder/'manifest.json',manifest);atomic(DATA/'atlas-current.json',manifest);status(status=manifest['status'],done=len(done))
        from pack_atlas import pack
        status(status='packing')
        print('ARCHIVE',pack(version),flush=True)
        status(status=manifest['status'])
    finally:
        c.simSetVehiclePose(initial,True)
if __name__=='__main__':
    try:main()
    except Exception as exc:
        atomic(DATA/'atlas-job.json',{'status':'failed','error':str(exc),'updatedAt':int(time.time()*1000)})
        raise


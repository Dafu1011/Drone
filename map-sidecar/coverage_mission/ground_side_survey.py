"""Two disjoint sets of shallow-angle depth probes from exterior, open columns."""
import json
import math
from pathlib import Path
import time

import numpy as np
from scipy import ndimage

from .district import DistrictAtlas, atomic_json
from .scene_detail_survey import ROOT, SCENES
from .search_targets import scene_world


def stations(world):
    # Only place a survey camera where the original overhead DSM certifies an open column.
    g, h = world.ground, world.surface
    low = np.isfinite(g)&np.isfinite(h)&(world.calibration_labels==1)
    local_top = ndimage.maximum_filter(np.where(np.isfinite(h),h,np.inf),
                    size=2*math.ceil(1.5/world.resolution)+1, mode='constant',cval=np.inf)
    clear = low & (local_top<g+2.) & (g<np.nanmedian(g[low])+2.)
    yy,xx=np.where(clear)
    xy=world.points[yy*world.w+xx,:2]
    sets=[[],[]]
    if not len(xy): return sets
    for j, (dx,dy) in enumerate(((7,7),(23,23))):
        for y in np.arange(world.bounds[1]+dy,world.bounds[3]+12,32):
            for x in np.arange(world.bounds[0]+dx,world.bounds[2]+12,32):
                ds=(xy[:,0]-x)**2+(xy[:,1]-y)**2
                i=int(np.argmin(ds))
                if ds[i]>21**2: continue
                # Each holdout camera centre is at least six metres from every fit centre.
                if any(np.linalg.norm(xy[i]-p[:2])<6. for ss in sets for p in ss):continue
                sets[j].append(np.r_[xy[i],g[yy[i],xx[i]]+5.5+j])
    return sets


def reduce_frame(frame,hfov,bounds,shape,reference,rotation):
    # Store actual first-return floor-band samples. Multiple pixels from one pose
    # do not count as multiple independent viewing positions.
    h,w=frame.height,frame.width
    depth=np.asarray(frame.image_data_float,np.float32).reshape(h,w)
    yy,xx=np.indices((h,w),dtype=np.float32); f=w/(2*math.tan(math.radians(hfov/2)))
    u,v=(xx-(w-1)/2)/f,(yy-(h-1)/2)/f
    take=np.isfinite(depth)&(depth>.4)&(depth*np.sqrt(1+u*u+v*v)<52.)
    d,u,v=depth[take],u[take],v[take]
    p,q=frame.camera_position,frame.camera_orientation
    M=rotation([q.x_val,q.y_val,q.z_val,q.w_val])
    n,e,down=[v0+d*(M[k,0]+M[k,1]*u+M[k,2]*v) for k,v0 in enumerate([p.x_val,p.y_val,p.z_val])]
    ix=np.floor((e-bounds[0])/.5).astype(int);iy=np.floor((n-bounds[1])/.5).astype(int)
    take=(ix>=0)&(iy>=0)&(ix<shape[1])&(iy<shape[0])&(-down>=reference-2)&(-down<=reference+3)
    ids=iy[take]*shape[1]+ix[take]; z=-down[take]
    if not len(ids):return np.empty(0,np.int32),np.empty(0,np.float32)
    order=np.lexsort((z,ids));ids,z=ids[order],z[order]
    keys,first,count=np.unique(ids,return_index=True,return_counts=True)
    # Require a locally coherent return surface to reject mixed vertical edges.
    take=(count>=3)&(z[first+(count*3//4)]-z[first+count//4]<=.15)
    return keys[take].astype(np.int32),z[(first+count//2)[take]].astype(np.float32)


def refinement_stations(w,folder,scene):
    from .scene_ground_review import statistics
    old=json.loads((folder/(scene+'.json')).read_text('utf8'))
    shape=tuple(old['shape'])
    with np.load(folder/(scene+'.npz')) as f:
        l,r=[statistics(f['ids'+str(j)],f['z'+str(j)],shape,1) for j in (0,1)]
    ratio=round(w.resolution/.5)
    pending=np.repeat(np.repeat(w.calibration_labels==0,ratio,axis=0),ratio,axis=1)
    debt=pending&~(np.abs(l-r)<=.15)
    dist=ndimage.uniform_filter(debt.astype(np.float32),size=81,mode='constant')
    known=w.calibration_labels==1
    local_h=ndimage.maximum_filter(np.where(np.isfinite(w.surface),w.surface,np.inf),
        size=2*math.ceil(1./w.resolution)+1,mode='constant',cval=np.inf)
    open_floor=known&(local_h<w.ground+1.5)&(w.ground<np.nanmedian(w.ground[known])+2.)
    locations=[[],[]];previous=[np.array(g) for g in old['groups']]
    angles=[{},{}];step=round(32/w.resolution)
    for j in (0,1):
        for y in range(0,w.h,step):
            for x in range(0,w.w,step):
                ry,rx=np.where(open_floor[y:y+step:4,x:x+step:4])
                if not len(ry):continue
                yy=y+ry*4;xx=x+rx*4
                xy=w.points[yy*w.w+xx,:2]
                scores=dist[yy*ratio,xx*ratio]
                if max(scores)<.012:continue
                occupied=np.vstack([*previous,*[np.array(g) for g in locations if g]])
                clear=np.min(np.sum((xy[:,None,:]-occupied[None,:,:2])**2,axis=2),axis=1)>=6.1**2
                if not clear.any():continue
                k=int(np.argmax(np.where(clear,scores,-1)))
                px,py=xx[k]*ratio,yy[k]*ratio
                y0,x0=max(0,py-54),max(0,px-54)
                dy,dx=np.where(debt[y0:py+55,x0:px+55]);dy+=y0-py;dx+=x0-px
                near=(dx*dx+dy*dy>=16)&(dx*dx+dy*dy<=54**2)
                if np.count_nonzero(near)<16:continue
                bearings=np.mod(np.degrees(np.arctan2(dx[near],dy[near])),360.)
                directions=np.arange(0,360,45)
                counts=np.array([np.sum(np.abs((bearings-a+180)%360-180)<=45) for a in directions])
                best=int(np.argmax(counts));counts[[best,(best+1)%8,(best-1)%8]]=0
                selected=[int(directions[best])]
                if max(counts)>=12:selected.append(int(directions[np.argmax(counts)]))
                angles[j][len(locations[j])]=selected
                locations[j].append(np.r_[xy[k], w.ground[yy[k],xx[k]]+2.7+j*.6])
    return locations,angles


def run(root=ROOT,refine=False):
    import fast_rpc
    import airsim
    from mapping import rotation
    from scene_identity import scene_identity
    atlas=DistrictAtlas(root)
    c=airsim.VehicleClient(port=41455,timeout_value=35)
    settings=json.loads(c.getSettingsString())
    if settings.get('SimMode')!='ComputerVision' or settings.get('ApiServerPort')!=41455:
        raise RuntimeError('Expected the dedicated exterior ground survey')
    if scene_identity(c)!=atlas.atlas['fingerprint']:raise RuntimeError('Ground survey scene identity mismatch')
    initial=c.simGetVehiclePose()
    folder=Path(root)/'data'/'scene-ground-probes'/atlas.atlas['version'];folder.mkdir(parents=True,exist_ok=True)
    initial_fov=float(c.simGetCameraInfo('0').fov)
    c.simSetCameraFov('0',95.)
    try:
        hfov=float(c.simGetCameraInfo('0').fov)
        if abs(hfov-95)>.05: raise RuntimeError('Unexpected ground survey camera FOV')
        for scene in SCENES:
            w=scene_world(atlas,scene,apply_height_calibration=False);b=w.bounds
            shape=tuple(map(int,np.rint((np.array(b[2:])-b[:2])[::-1]/.5)))
            floor=float(np.median(w.ground[w.calibration_labels==1]))
            groups,angles=refinement_stations(w,folder,scene) if refine else (stations(w),None)
            key=scene+('-refine' if refine else '')
            meta=folder/(key+'.json');out=folder/(key+'.npz')
            if meta.is_file() and out.is_file() and json.loads(meta.read_text('utf8')).get('fingerprint')==atlas.atlas['fingerprint']:continue
            data={};frames=[]
            for split,places in enumerate(groups):
                keys=[];values=[]
                for k,location in enumerate(places):
                    x,y,z=location; position=[y,x,-z]
                    headings=angles[split][k] if refine else np.arange(0,360,90)+45*split
                    for yaw in headings:
                        q=airsim.to_quaternion(math.radians(-12 if refine else -18),0,math.radians(yaw))
                        dest=airsim.Pose(airsim.Vector3r(*position),q)
                        for attempt in range(4):
                            c.simSetVehiclePose(dest,True)
                            time.sleep(.055+.045*attempt)
                            frame=c.simGetImages([airsim.ImageRequest('0',1,True,False)])[0]
                            p,actual=frame.camera_position,frame.camera_orientation
                            alignment=abs(sum(getattr(q,key)*getattr(actual,key) for key in ('x_val','y_val','z_val','w_val')))
                            if (np.linalg.norm(np.subtract([p.x_val,p.y_val,p.z_val],position))<1 and alignment>.999 and
                                (frame.width,frame.height)==(512,384) and (not frames or int(frame.time_stamp)>frames[-1]['stamp'])):break
                        else:raise RuntimeError(scene+': depth pose, orientation or timestamp mismatch')
                        ids,heights=reduce_frame(frame,hfov,b,shape,floor,rotation)
                        keys.append(ids);values.append(heights)
                        frames.append(dict(split=split,station=k,yaw=int(yaw),cameraNED=[p.x_val,p.y_val,p.z_val],stamp=int(frame.time_stamp),validCells=len(ids)))
                data['ids'+str(split)]=np.concatenate(keys) if keys else np.empty(0,np.int32)
                data['z'+str(split)]=np.concatenate(values) if values else np.empty(0,np.float32)
            tmp=out.with_suffix('.tmp')
            with tmp.open('wb') as stream:np.savez_compressed(stream,**data)
            tmp.replace(out)
            atomic_json(meta,dict(scene=scene,bounds=b,shape=shape,resolution=.5,fingerprint=atlas.atlas['fingerprint'],
                groups=[[p.tolist() for p in group] for group in groups],frames=frames,missionCoverageCredited=False))
            print(scene,'exterior stations',list(map(len,groups)),'verified frames',len(frames),flush=True)
    finally:
        c.simSetVehiclePose(initial,True)
        c.simSetCameraFov('0',initial_fov)


if __name__=='__main__':
    import argparse
    parser=argparse.ArgumentParser()
    parser.add_argument('--refine',action='store_true',help='Take lower views toward unresolved ground from additional exterior stations')
    run(refine=parser.parse_args().refine)

"""Tiled District01 mapping: native 0.1m imagery, 0.5m calibrated terrain,
10m overview and local high-resolution flight windows. Never allocate 672M cells.
"""
import argparse
from collections import OrderedDict
import json
from pathlib import Path
import time
import threading
import numpy as np
from scipy import ndimage as ndi
from .world import World

BOUNDS=[-6100.,4900.,-2900.,7000.]
CAL_RES=.5

def atomic_json(path,data):
    path=Path(path);path.parent.mkdir(parents=True,exist_ok=True)
    temp=path.with_suffix('.tmp');temp.write_text(json.dumps(data,ensure_ascii=False,allow_nan=False,indent=2),encoding='utf-8');temp.replace(path)

def classify_terrain(surface,valid_fraction,resolution=.5):
    """Progressive morphology + local relief/slope. Unknown is not assigned ground.

    Returns geometric ground candidates, NOT semantic labels or certified DTM.
    """
    known=np.isfinite(surface)&(valid_fraction>=.8)
    if not known.any():return np.full_like(surface,np.nan),np.zeros(surface.shape,np.uint8)
    nearest=ndi.distance_transform_edt(~np.isfinite(surface),return_distances=False,return_indices=True)
    filled=surface[tuple(nearest)].copy();dtm=filled.copy()
    for metres in (3,8,20,45,90,160):
        size=int(metres/resolution)|1
        opened=ndi.grey_opening(dtm,size=(size,size),mode='nearest')
        threshold=.3+.015*metres
        dtm=np.where(dtm-opened>threshold,opened,dtm)
    dtm=ndi.median_filter(dtm,size=5)
    gy,gx=np.gradient(dtm,resolution);slope=np.hypot(gx,gy)
    residual=surface-dtm
    rough=ndi.maximum_filter(filled,size=3)-ndi.minimum_filter(filled,size=3)
    labels=np.zeros(surface.shape,np.uint8)
    labels[known&(residual>1.2)]=2
    labels[known&(np.abs(residual)<=.4)&(rough<=.6)&(slope<=.25)]=1
    # Poorly supported transitions stay unknown; there is no fixed world-height threshold.
    return dtm.astype(np.float32),labels


def supported_ground_labels(ground,labels,regional_floor):
    """Elevated flat patches may be roofs. Without nearby terrain support,
    retain them as unknown rather than certifying them as ground or deleting area.
    """
    result=labels.copy()
    result[(labels==1)&(ground>regional_floor+3.)]=0
    return result


def calibrate(root,force=False):
    root=Path(root);manifest=json.loads((root/'data/atlas-current.json').read_text(encoding='utf-8-sig'))
    out=root/'data/coverage-district01';out.mkdir(parents=True,exist_ok=True)
    previous=out/'manifest.json'
    if previous.exists():
        prior=json.loads(previous.read_text(encoding='utf-8'))
        if prior.get('atlasVersion')!=manifest['version'] or prior.get('fingerprint')!=manifest['fingerprint']:force=True
    tiles=[t for t in manifest['tiles'] if t.get('region')=='District01' and t.get('kind')=='district-detail' and t.get('status')=='captured']
    if len(tiles)!=176:raise ValueError('District01 requires all 176 native tiles')
    summary=dict(schema=2,region='District01',name='01 核心南区',bounds=BOUNDS,resolution=CAL_RES,
                 atlasVersion=manifest['version'],fingerprint=manifest['fingerprint'],sceneId=manifest['sceneId'],
                 method='progressive morphology + roughness + slope + cross-tile low-ground support; live depth holdout checks stored separately',
                 groundVerified=False,tiles=[],status='building')
    started=time.monotonic()
    for i,tile in enumerate(tiles):
        path=out/(tile['id']+'.npz');b=tile['bounds'];r=tile['resolution']
        H,W=round((b[3]-b[1])/r),round((b[2]-b[0])/r);factor=round(CAL_RES/r)
        if force or not path.exists():
            source=root/'data/atlases'/manifest['version']/(tile['id']+'-dsm.f32')
            a=np.memmap(source,dtype='<f4',mode='r',shape=(H,W))
            blocks=a.reshape(H//factor,factor,W//factor,factor)
            count=np.isfinite(blocks).sum(axis=(1,3));valid=count/(factor*factor)
            maximum=np.max(np.nan_to_num(blocks,nan=-np.inf),axis=(1,3));maximum[count==0]=np.nan
            # Obstacle surface is maximum; terrain model follows lower supported surfaces.
            dtm,labels=classify_terrain(maximum,valid,CAL_RES)
            np.savez_compressed(path,surface=maximum.astype(np.float32),ground=dtm,labels=labels,valid=valid.astype(np.float16))
        with np.load(path) as data:labels=data['labels'];valid=data['valid']
        core=tile['coreBounds'];x0=round((core[0]-b[0])/CAL_RES);x1=round((core[2]-b[0])/CAL_RES)
        y0=round((b[3]-core[3])/CAL_RES);y1=round((b[3]-core[1])/CAL_RES);l=labels[y0:y1,x0:x1]
        summary['tiles'].append(dict(id=tile['id'],bounds=b,coreBounds=core,
            groundArea=float((l==1).sum()*CAL_RES**2),nonGroundArea=float((l==2).sum()*CAL_RES**2),unknownArea=float((l==0).sum()*CAL_RES**2)))
        if i%10==0 or i==len(tiles)-1:
            atomic_json(out/'progress.json',dict(done=i+1,total=len(tiles),seconds=round(time.monotonic()-started,1)))
            print('CALIBRATION',i+1,'/',len(tiles),flush=True)
    for key in ('groundArea','nonGroundArea','unknownArea'):summary[key]=sum(t[key] for t in summary['tiles'])
    # A single tile cannot distinguish a wide, flat roof from terrain. Cross-tile
    # low-ground anchors quarantine those ambiguous elevated candidate patches.
    anchors=[];centres=[]
    for t in summary['tiles']:
        with np.load(out/(t['id']+'.npz')) as a:
            values=a['ground'][(a['labels']==1)&np.isfinite(a['ground'])]
            anchors.append(float(np.percentile(values,10)) if len(values) else np.nan)
        b=t['coreBounds'];centres.append([(b[0]+b[2])/2,(b[1]+b[3])/2])
    anchors=np.array(anchors);centres=np.array(centres);quarantined=0.
    for i,t in enumerate(summary['tiles']):
        nearby=(np.linalg.norm(centres-centres[i],axis=1)<=320)&np.isfinite(anchors)
        if not nearby.any():continue
        reference=float(np.median(anchors[nearby]));path=out/(t['id']+'.npz')
        with np.load(path) as a:data={key:a[key] for key in a.files}
        labels=supported_ground_labels(data['ground'],data['labels'],reference)
        b=t['bounds'];core=t['coreBounds'];x0=round((core[0]-b[0])/CAL_RES);x1=round((core[2]-b[0])/CAL_RES)
        y0=round((b[3]-core[3])/CAL_RES);y1=round((b[3]-core[1])/CAL_RES);l=labels[y0:y1,x0:x1]
        moved=float(((data['labels'][y0:y1,x0:x1]==1)&(l==0)).sum()*CAL_RES**2)
        if np.any(labels!=data['labels']):data['labels']=labels;np.savez_compressed(path,**data)
        t.update(groundArea=float((l==1).sum()*CAL_RES**2),nonGroundArea=float((l==2).sum()*CAL_RES**2),unknownArea=float((l==0).sum()*CAL_RES**2),regionalFloor=reference)
        quarantined+=moved
    previous=out/'manifest.json'
    old_quarantine=json.loads(previous.read_text(encoding='utf-8')).get('elevatedGroundQuarantineArea',0) if previous.exists() and not force else 0
    summary['elevatedGroundQuarantineArea']=old_quarantine+quarantined
    for key in ('groundArea','nonGroundArea','unknownArea'):summary[key]=sum(t[key] for t in summary['tiles'])
    summary['targetArea']=summary['groundArea']+summary['unknownArea'];summary['status']='calibrated-geometric'
    summary['createdAt']=time.strftime('%Y-%m-%dT%H:%M:%S');summary['seconds']=round(time.monotonic()-started,2)
    atomic_json(out/'manifest.json',summary);return summary


class DistrictAtlas:
    def __init__(self,root):
        self.root=Path(root);self.folder=self.root/'data/coverage-district01'
        self.meta=json.loads((self.folder/'manifest.json').read_text(encoding='utf-8'))
        self.atlas=json.loads((self.root/'data/atlas-current.json').read_text(encoding='utf-8-sig'))
        if self.meta['atlasVersion']!=self.atlas['version'] or self.meta['fingerprint']!=self.atlas['fingerprint']:
            raise ValueError('Calibration does not match atlas; rebuild calibration')
        self.cache=OrderedDict();self._overview=None;self._cache_lock=threading.RLock()
        offsets=self.folder/'live-offsets.json';self.offsets=json.loads(offsets.read_text()) if offsets.exists() else {}
        if self.offsets and self.offsets.get('fingerprint')!=self.meta['fingerprint']:raise ValueError('Live calibration scene mismatch')
        self.signature=self.meta['createdAt']+json.dumps(self.offsets,sort_keys=True)

    def tile(self,t):
        with self._cache_lock:
            key=t['id']
            if key not in self.cache:
                with np.load(self.folder/(key+'.npz')) as data:self.cache[key]={k:data[k] for k in data.files}
                correction=self.offsets.get('tiles',{}).get(key)
                if correction:
                    a=self.cache[key];a['ground']=a['ground']+correction['offset'];a['surface']=a['surface'].copy()
                    a['surface'][a['labels']==1]+=correction['offset']
                if len(self.cache)>8:self.cache.popitem(last=False)
            self.cache.move_to_end(key);return self.cache[key]

    def query(self,xy):
        xy=np.asarray(xy,float).reshape(-1,2);z=np.full(len(xy),np.nan);g=z.copy();labels=np.zeros(len(xy),np.uint8)
        for t in self.meta['tiles']:
            x,y,X,Y=t['coreBounds'];select=(xy[:,0]>=x)&(xy[:,0]<X)&(xy[:,1]>=y)&(xy[:,1]<Y)
            ids=np.flatnonzero(select)
            if not len(ids):continue
            a=self.tile(t);b=t['bounds'];col=np.floor((xy[ids,0]-b[0])/CAL_RES).astype(int);row=np.floor((b[3]-xy[ids,1])/CAL_RES).astype(int)
            z[ids]=a['surface'][row,col];g[ids]=a['ground'][row,col];labels[ids]=a['labels'][row,col]
        return z,g,labels

    def world(self,bounds=None,resolution=10):
        overview=bounds is None and resolution==10
        if overview and self._overview is not None:return self._overview
        cached=self.folder/'overview.npz'
        if overview and cached.exists():
            with np.load(cached) as a:
                if str(a['signature'])==self.signature:
                    w=World(BOUNDS.copy(),10,a['surface'],a['ground'],a['target'],'01 核心南区',[],json.loads(str(a['metadata'])))
                    w.target_area=a['target_area'];w.calibration_labels=a['labels'];self._overview=w;return w
        bounds=np.asarray(bounds if bounds is not None else BOUNDS,float)
        bounds[:2]=np.floor(bounds[:2]/resolution)*resolution;bounds[2:]=np.ceil(bounds[2:]/resolution)*resolution
        width,height=np.rint((bounds[2:]-bounds[:2])/resolution).astype(int)
        if width*height>180000:raise ValueError('Use tiled local coverage for high-resolution district observations')
        surface=np.full((height,width),np.nan,np.float32);ground=surface.copy();label=np.zeros((height,width),np.uint8)
        # Conservative aggregation from every 0.5m source cell, never centre-only obstacle sampling.
        totals=np.zeros(height*width,np.uint16);ng=np.zeros_like(totals);valid=np.zeros_like(totals);known_ground=np.zeros_like(totals)
        mins=np.full(height*width,np.inf);maxima=np.full(height*width,-np.inf)
        for t in self.meta['tiles']:
            x,y,X,Y=t['coreBounds'];cx,cy,cX,cY=max(x,bounds[0]),max(y,bounds[1]),min(X,bounds[2]),min(Y,bounds[3])
            if cx>=cX or cy>=cY:continue
            a=self.tile(t);b=t['bounds'];c0=round((cx-b[0])/CAL_RES);c1=round((cX-b[0])/CAL_RES);r0=round((b[3]-cY)/CAL_RES);r1=round((b[3]-cy)/CAL_RES)
            z=a['surface'][r0:r1,c0:c1];g=a['ground'][r0:r1,c0:c1];l=a['labels'][r0:r1,c0:c1]
            yy,xx=np.indices(z.shape);ix=np.floor((cx+(xx+.5)*CAL_RES-bounds[0])/resolution).astype(int)
            iy=np.floor((cY-(yy+.5)*CAL_RES-bounds[1])/resolution).astype(int);ids=(iy*width+ix).ravel()
            np.add.at(totals,ids,1);np.add.at(valid,ids,np.isfinite(z).ravel());np.add.at(ng,ids,(l==2).ravel());np.add.at(known_ground,ids,(l==1).ravel())
            np.maximum.at(maxima,ids,np.nan_to_num(z.ravel(),nan=-np.inf));np.minimum.at(mins,ids,np.nan_to_num(g.ravel(),nan=np.inf))
        good=(totals>0)&(valid>=totals*.9);surface.ravel()[good]=maxima[good];ground.ravel()[np.isfinite(mins)]=mins[np.isfinite(mins)]
        label.ravel()[(totals>0)&(ng==totals)]=2;label.ravel()[(totals>0)&(known_ground==totals)]=1
        target=label!=2
        metadata=dict(source='atlas',region='District01',atlasVersion=self.meta['atlasVersion'],fingerprint=self.meta['fingerprint'],
            sceneId=self.meta['sceneId'],groundVerified=False,calibrated=True,groundMaskRevision=self.meta['createdAt'],groundResolution=CAL_RES,nativeImageResolution=.1,
            districtBounds=BOUNDS,scope='district' if bounds.tolist()==BOUNDS else 'local',
            districtTargetArea=self.meta['targetArea'],districtGroundArea=self.meta['groundArea'],districtUnknownArea=self.meta['unknownArea'],
            warning='地面掩膜已做地形、坡度与粗糙度校准；未知区保留。局部深度验收不等于全区语义真值。')
        w=World(bounds.tolist(),resolution,surface,ground,target,'01 核心南区',[],metadata)
        w.target_area=(totals-ng).astype(float)*CAL_RES**2
        w.calibration_labels=label
        if overview:
            self._overview=w
            try:np.savez_compressed(cached,signature=self.signature,surface=w.surface,ground=w.ground,target=w.target,target_area=w.target_area,labels=label,metadata=json.dumps(metadata,ensure_ascii=False))
            except PermissionError:pass
        return w

    def local(self,position,size=160,resolution=1):
        x,y=position[:2];b=[max(BOUNDS[0],x-size/2),max(BOUNDS[1],y-size/2),min(BOUNDS[2],x+size/2),min(BOUNDS[3],y+size/2)]
        return self.world(b,resolution)

    def imagery(self):
        regions=[r for r in self.atlas['regions'] if r['id']=='District01' or r['id'].startswith('Scene')]
        bounds=[min(r['bounds'][0] for r in regions),min(r['bounds'][1] for r in regions),
                max(r['bounds'][2] for r in regions),max(r['bounds'][3] for r in regions)]
        tiles=[t for t in self.atlas['tiles'] if t.get('region') in ('District01','District02') and t.get('kind') in ('district-overview','display-detail','district-detail')]
        from .scene_detail_survey import detail_index
        _,detail=detail_index(self.root,self.atlas)
        tiles.extend(dict(id='uhd-'+t['id'],source=t['id'],bounds=t['bounds'],kind='scene-detail-rgb',
                          resolution=detail['resolution']) for t in detail.get('tiles',[]))
        return dict(version=self.atlas['version'],bounds=bounds,districtBounds=BOUNDS,regions=regions,
                    nativeResolution=.1,sceneImageResolution=detail.get('resolution',.1),tiles=tiles,calibration=self.meta)

if __name__=='__main__':
    p=argparse.ArgumentParser();p.add_argument('--force',action='store_true');a=p.parse_args()
    calibrate(Path(__file__).resolve().parents[1],a.force)

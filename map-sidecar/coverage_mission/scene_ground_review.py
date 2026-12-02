"""Publish reproducible 0.5 m ground evidence for all six survey ROIs."""
import hashlib
import json
from pathlib import Path
import time
import uuid

import numpy as np
from scipy import ndimage

from .district import DistrictAtlas, atomic_json
from .scene_calibration import apply_calibration, signature
from .scene_detail_survey import GSD, ROOT, SCENES, overlap, write_orthophoto, detail_index
from .world import World

RES = .5
# Largest native height spread admitted to either registered overhead layer.
FLAT_RETURN_SPREAD = .24
REASONS = ('previous_ground','previous_exclusion','overhead_ground','exterior_ground',
           'exterior_and_overhead_ground','raised_top_lower_ground_unresolved',
           'depth_or_local_floor_disagreement','insufficient_independent_ground_returns',
           'registered_open_ground')
PENDING_CODES=(5,6,7)


def file_hash(path):
    h=hashlib.sha256()
    with Path(path).open('rb') as stream:
        for part in iter(lambda:stream.read(1024*1024),b''):h.update(part)
    return h.hexdigest()


def base_signature(atlas,world):
    digest=hashlib.sha256(signature(atlas,world).encode('ascii'))
    for raster in (world.ground,world.surface,world.calibration_labels,world.known):
        digest.update(np.ascontiguousarray(raster).tobytes())
    return digest.hexdigest()


def statistics(ids,z,shape,min_count):
    out=np.full(np.prod(shape),np.nan,np.float32)
    if len(ids):
        order=np.lexsort((z,ids));ids,z=ids[order],z[order]
        keys,first,count=np.unique(ids,return_index=True,return_counts=True)
        good=(count>=min_count)&(z[first+(count*3//4)]-z[first+count//4]<=.18)
        out[keys[good]]=z[(first+count//2)[good]]
    return out.reshape(shape)


def archive_levels(points,bounds,shape):
    ids=[];zs=[]
    for start in range(0,len(points),300000):
        p=points[start:start+300000]
        good=np.isfinite(p).all(axis=1)&(p[:,0]>=bounds[0])&(p[:,0]<bounds[2])&(p[:,1]>=bounds[1])&(p[:,1]<bounds[3])
        q=p[good]
        xy=np.floor((q[:,:2]-bounds[:2])/RES).astype(np.int32)
        ids.append(xy[:,1]*shape[1]+xy[:,0]);zs.append(q[:,2])
    return statistics(np.concatenate(ids),np.concatenate(zs),shape,3)


def overlap_slices(bounds,tile,resolution):
    x,y=np.maximum(bounds[:2],tile[:2]);X,Y=np.minimum(bounds[2:],tile[2:])
    if x>=X or y>=Y:return None
    def r(v):return int(round(v/resolution))
    return (slice(r((y-bounds[1])),r((Y-bounds[1]))),slice(r((x-bounds[0])),r((X-bounds[0])))),(x,y,X,Y)


def top_surveys(atlas,scene,bounds,shape,detail,folder,independent=None):
    top=np.full(shape,np.nan,np.float32); high=top.copy();low=top.copy();precision=top.copy()
    pixels=0;total=0;source_ids=[];added=0
    for t in atlas.atlas['tiles']:
        if t.get('kind')!='district-detail' or t.get('status')!='captured' or not overlap(bounds,t['coreBounds']):continue
        dst,b=overlap_slices(bounds,t['coreBounds'],RES);tb=t['bounds'];r=t['resolution']
        width,height=np.rint((np.array(tb[2:])-tb[:2])/r).astype(int)
        path=atlas.root/'data/atlases'/atlas.atlas['version']/(t['id']+'-dsm.f32')
        a=np.memmap(path,mode='r',dtype='<f4',shape=(height,width))
        xa,xb=np.rint((np.array([b[0],b[2]])-tb[0])/r).astype(int)
        ya,yb=np.rint((tb[3]-np.array([b[3],b[1]]))/r).astype(int)
        sub=a[ya:yb,xa:xb][::-1];n=round(RES/r)
        blocks=sub.reshape(sub.shape[0]//n,n,sub.shape[1]//n,n)
        valid=np.isfinite(blocks);mx=np.max(np.where(valid,blocks,-np.inf),axis=(1,3))
        top[dst]=np.where(valid.sum(axis=(1,3))>=.9*n*n,mx,np.nan)
    for t in detail['tiles']:
        if scene not in t['scenes'] or not overlap(bounds,t['bounds']):continue
        dst,b=overlap_slices(bounds,t['bounds'],RES);tb=t['bounds']
        with np.load(folder/(t['id']+'-height.npz')) as f:a=f['height']
        xa,xb=np.rint((np.array([b[0],b[2]])-tb[0])/GSD).astype(int)
        ya,yb=np.rint((tb[3]-np.array([b[3],b[1]]))/GSD).astype(int)
        sub=a[ya:yb,xa:xb][::-1];n=round(RES/GSD)
        ext=detail.get('orthographic',{}).get(t['id'])
        if independent is not None and ext:
            # Read each native instrument separately before any hole filling.
            # Use the 10 cm depth at its original spacing, independently of RGB.
            primary,orthographic=independent
            raw=sub.reshape(sub.shape[0]//n,n,sub.shape[1]//n,n)
            finite=np.isfinite(raw);fraction=finite.mean(axis=(1,3))
            pmax=np.max(np.where(finite,raw,-np.inf),axis=(1,3))
            pmin=np.min(np.where(finite,raw,np.inf),axis=(1,3))
            good=(fraction>=.90)&((pmax-pmin)<=FLAT_RETURN_SPREAD)
            # At long ranges a half-float depth unit can exceed the curb height.
            if abs(t['cameraNED'][2])<510.:
                avg=np.where(finite,raw,0.).sum(axis=(1,3))/np.maximum(1,finite.sum(axis=(1,3)))
                primary[dst]=np.where(good,avg,np.nan)
            with np.load(folder/(t['id']+'-ortho-depth.npz')) as data:
                north,east,down=data['cameraNED'];span=float(data['span']);depth=data['depth']
            if abs(down)<510.:
                pitch=span/depth.shape[1]; k=round(RES/pitch)
                ncol=round((b[2]-b[0])/pitch);nrow=round((b[3]-b[1])/pitch)
                ix=np.floor((b[0]+(np.arange(ncol)+.5)*pitch-east+span/2)/pitch).astype(int)
                iy=np.floor((north+span/2-b[1]-(np.arange(nrow)+.5)*pitch)/pitch).astype(int)
                alt=(-down-depth[iy[:,None],ix]).reshape(nrow//k,k,ncol//k,k)
                good=np.isfinite(alt).all(axis=(1,3))&(np.ptp(alt,axis=(1,3))<=FLAT_RETURN_SPREAD)
                orthographic[dst]=np.where(good,alt.mean(axis=(1,3)),np.nan)
        if ext and ext['additionalPixels']:
            from PIL import Image
            with Image.open(folder/(t['id']+'-extra.png')) as im:
                extra=np.asarray(im.getchannel('A'))[ya:yb,xa:xb][::-1]>0
            with np.load(folder/(t['id']+'-ortho-depth.npz')) as data:
                north,east,down=data['cameraNED'];span=float(data['span']);ds=data['depth']
            ix=np.floor((b[0]+(np.arange(sub.shape[1])+.5)*GSD-east+span/2)*ds.shape[1]/span).astype(int)
            iy=np.floor((north+span/2-b[1]-(np.arange(sub.shape[0])+.5)*GSD)*ds.shape[0]/span).astype(int)
            alt=-down-ds[iy[:,None],ix]
            if np.any(extra & (~np.isfinite(alt)|np.isfinite(sub))):raise ValueError('Invalid orthographic supplement')
            sub=np.where(extra,alt,sub);added+=int(extra.sum())
        blocks=sub.reshape(sub.shape[0]//n,n,sub.shape[1]//n,n)
        valid=np.isfinite(blocks);count=valid.sum(axis=(1,3));enough=count>=.9*n*n
        mx=np.max(np.where(valid,blocks,-np.inf),axis=(1,3))
        mn=np.min(np.where(valid,blocks,np.inf),axis=(1,3))
        # Even a partial valid high return can block flight. It cannot open an unknown column.
        view=top[dst]; use=(count>0)&(np.isfinite(view)|enough)
        view[use]=np.fmax(view[use],mx[use])
        high[dst]=np.where(enough,mx,np.nan)
        low[dst]=np.where(enough,mn,np.nan)
        precision[dst]=max(.1,2.**(np.floor(np.log2(abs(t['cameraNED'][2])))-11))
        pixels+=int(count.sum());total+=sub.size;source_ids.append(t['id'])
    assert total==int(np.prod(shape))*(round(RES/GSD)**2)
    return top,high,low,precision,dict(validPixels=pixels,totalPixels=total,orthographicAddedPixels=added,tiles=source_ids)


def align_exterior(labels,ground,fit,hold,left,right):
    stable=(labels==1)&(np.abs(fit-hold)<=.2)&(np.abs(fit-ground)<=.4)&(np.abs(left-right)<=.15)
    rows,cols=np.indices(ground.shape)
    # Hold out entire 4 m strips in a checkerboard. Use the other camera group
    # and other XY cells for validation of every local translation.
    train=((rows//8+cols//8)%2)==0
    offsets=np.full(ground.shape,np.nan,np.float32)
    residuals=[];shifts=[]
    for y in range(0,ground.shape[0],48):
        for x in range(0,ground.shape[1],48):
            area=np.s_[max(0,y-24):y+72,max(0,x-24):x+72]
            a=stable[area]&train[area];b=stable[area]&~train[area]
            if min(a.sum(),b.sum())<24:continue
            shift=float(np.median((fit[area]-left[area])[a]))
            differences=np.abs((hold[area]-right[area])[b]-shift)
            if abs(shift)>.6 or np.percentile(differences,95)>.12:continue
            dst=np.s_[y:y+48,x:x+48]
            offsets[dst]=shift;shifts.append(shift)
            # Report held-out cells in the nonoverlapping core only.
            test=stable[dst]&~train[dst]
            residuals.extend(np.abs((hold[dst]-right[dst])[test]-shift).tolist())
    distances=ndimage.distance_transform_edt(~stable,sampling=RES)
    offsets[distances>22.]=np.nan
    record=dict(acceptedPatches=len(shifts),validationCells=len(residuals),
        medianShiftMeters=float(np.median(shifts)) if shifts else None,
        validationP95Meters=float(np.percentile(residuals,95)) if residuals else None)
    return offsets,record


def adjudicate(labels,ground,top,high,low,quant,fit,hold,left,right):
    overhead=np.isfinite(fit)&np.isfinite(hold)&(np.abs(fit-hold)<=.2)
    anchor=(labels==1)&overhead&np.isfinite(ground)&(np.abs(fit-ground)<=.4)
    if not anchor.any():raise ValueError('No independently measured reference terrain')
    dist,indices=ndimage.distance_transform_edt(~anchor,return_indices=True,sampling=RES)
    floor=fit[tuple(indices)]
    def near(z):return np.isfinite(z)&(np.abs(z-floor)<=.20+.025*np.minimum(dist,12.))
    outdoor=(dist<=10.)&np.isfinite(high)&overhead&near(fit)&(np.abs(high-fit)<=.22+quant)&(high-low<=.45+quant)
    side_pair=(dist<=22.)&near(left)&near(right)&(np.abs(left-right)<=.15)
    # A measured lower road beside a higher pavement can be separated by a curb.
    # Accept the step only on a coherent patch with two exterior views and
    # neighbouring established floor support. Do not extend this rule to raised objects.
    joint=np.isfinite(left)&(np.abs(left-right)<=.15)
    close=joint&(dist<=3.)&(left<=floor)&(floor-left<=.45)
    neighbours=np.zeros(labels.shape,np.uint8)
    padded=np.pad(np.where(joint,left,np.nan),1,constant_values=np.nan)
    for dy in range(3):
        for dx in range(3):
            neighbours+=(np.abs(padded[dy:dy+labels.shape[0],dx:dx+labels.shape[1]]-left)<=.10)
    side_pair |= close&(neighbours>=6)
    # At curbs the closest reference may be on a different level. Check for
    # several independently validated anchors on the measured level nearby.
    for band in np.unique(np.floor(fit[anchor]/.20).astype(int)):
        centre=(band+.5)*.20
        refs=anchor&(np.abs(fit-centre)<=.10)
        if not refs.any():continue
        support=ndimage.uniform_filter(refs.astype(np.float32),size=17,mode='constant')*289
        side_pair |= joint&(neighbours>=5)&(support>=3)&(np.abs(left-centre)<=.14)&(np.abs(right-centre)<=.14)
    side=np.where(np.isfinite(left),left,right)
    corroborated=(dist<=15.)&overhead&near(fit)&near(side)&(np.abs(side-fit)<=.15)
    previous=labels.copy();unknown=previous==0
    verdict=np.full(labels.shape,7,np.uint8);verdict[previous==1]=0;verdict[previous==2]=1
    verdict[unknown&(np.isfinite(fit)|np.isfinite(hold)|np.isfinite(side))]=6
    verdict[unknown&(top>floor+1.5)]=5
    h_ok=np.isfinite(top)
    for code,mask,level in ((2,outdoor,fit),(4,corroborated,side),(3,side_pair,left)):
        accepted=unknown&mask&h_ok
        verdict[accepted]=code;labels[accepted]=1;ground[accepted]=level[accepted]
    return verdict,anchor


def review_open_ground(labels,ground,primary,ortho,verdict):
    joint=np.isfinite(primary)&np.isfinite(ortho)&(np.abs(primary-ortho)<=.12)&(labels!=2)
    # Connect on measured first returns at the same local level. The path and
    # the seed must have both measurements. A nearby roof across an edge cannot seed a component.
    seeds=joint&(labels==1)&(np.abs(ground-primary)<=.15)&(np.abs(ground-ortho)<=.15)
    accepted=np.zeros(labels.shape,bool)
    if seeds.any():
        distance=ndimage.distance_transform_edt(~seeds,sampling=RES)
        for band in np.unique(np.floor(primary[seeds]/.20).astype(int)):
            centre=(band+.5)*.20
            match=joint&(np.abs(primary-centre)<=.14)&(np.abs(ortho-centre)<=.14)
            component,ncomp=ndimage.label(match)
            count=np.bincount(component[seeds&match],minlength=ncomp+1)
            accepted|=(component!=0)&(count[component]>=4)&(distance<=8.)
    new=(labels==0)&accepted
    labels[new]=1;ground[new]=primary[new];verdict[new]=8
    return new


def _reviewed_upper_bounds(archive, original):
    """Independent near-ground bounds for vertical clearance and optical ground rays."""
    required = ('registeredPerspective', 'registeredOrthographic', 'overheadHoldout',
                'exteriorFit', 'exteriorHoldout', 'inheritedUpperBound')
    if not all(key in archive for key in required):
        return None, None
    ground, top, labels = (archive[key] for key in ('ground', 'top', 'labels'))
    perspective, ortho, overhead, side_fit, side_holdout, inherited = (archive[key] for key in required)
    ratio = round(original.resolution / RES)
    if ratio < 1 or not np.isclose(ratio * RES, original.resolution):
        return None, None
    base_top = np.repeat(np.repeat(original.surface, ratio, axis=0), ratio, axis=1)
    if any(layer.shape != ground.shape for layer in
           (base_top, top, labels, perspective, ortho, overhead, side_fit, side_holdout, inherited)):
        raise ValueError('Vertical ground evidence does not match the registered grid')
    # Keep the calibrated base surface. Reconcile at most one metre (one depth
    # unit in the 1500 m survey), and only over independently observed flat ground.
    supported = ((labels == 1) & ~inherited & np.isfinite(top) & np.isfinite(base_top)
                 & (top >= ground) & (top - ground <= 1.) & (base_top <= ground + .5))
    for measurement in (perspective, ortho, overhead, side_fit, side_holdout):
        supported &= np.isfinite(measurement) & (np.abs(measurement - ground) <= .15)
    supported &= (np.abs(perspective - ortho) <= .15) & (np.abs(side_fit - side_holdout) <= .15)
    # The two registered values are cell means. Add the full permitted native
    # spread so a sub-cell high return is covered by the bound.
    upper = np.maximum(base_top, np.maximum(perspective, ortho) + FLAT_RETURN_SPREAD)
    vertical = np.where(supported, upper, np.nan)
    # A low step recorded by the base survey can still be an obstacle in front
    # of the ground sample. Only discard a discrepant raw DSM top if it exceeds
    # the independent upper bound, or is within 2 cm of the registered floor.
    # Keep credible intermediate low returns, even on an otherwise flat road.
    optical = supported & (base_top <= ground + .15) & ((top > upper) | (top <= ground + .02))
    return vertical, np.where(optical, np.minimum(top, upper), np.nan)


def reviewed_vertical_upper(archive, original):
    """Independent upper bound for a parked simulator's takeoff or landing footprint."""
    return _reviewed_upper_bounds(archive, original)[0]


def load_review(atlas,original,scene):
    folder=Path(atlas.root)/'data'/'scene-ground-review'
    current=folder/'current.json'
    if not current.is_file():return original
    index=json.loads(current.read_text('utf8'))
    entry=index.get('scenes',{}).get(scene)
    if not entry or index['atlas']!=atlas.atlas['version'] or entry['baseSignature']!=base_signature(atlas,original):
        original.metadata['groundReviewStatus']='stale'
        return original
    path=folder/index['version']/(scene+'.npz')
    with np.load(path) as f:
        if str(f['signature'])!=entry['baseSignature'] or list(f['bounds'])!=original.bounds:
            raise ValueError(scene+': ground review registration mismatch')
        g,h,labels,verdict=f['ground'],f['top'],f['labels'],f['verdict']
        vertical_upper,optical_upper=_reviewed_upper_bounds(f,original)
    w=World(list(original.bounds),RES,h,g,labels!=2,original.name,[],dict(original.metadata))
    w.known &= labels!=0
    w.calibration_labels=labels
    w.ground_verdict=verdict
    w.reviewed_vertical_upper=vertical_upper
    w.reviewed_optical_upper=optical_upper
    w.target_area=w.target.astype(float).ravel()*RES**2
    w.metadata.update(groundResolution=RES,groundReview=entry['review'],groundMaskRevision=index['version'],
                      nativeImageResolution=GSD)
    w.metadata['heightCalibration']=dict(status='measured',resolution=RES,
        previousGrid=original.metadata.get('heightCalibration',{}),previousResolution=original.resolution,
        newlyMeasuredGroundCells=int(np.isin(verdict,[2,3,4,8]).sum()),
        eligibleGroundCells=int((labels==1).sum()),holdoutP95=entry['review']['heldoutP95Meters'],
        scope='Independently measured new ground; previous grid support is reported separately')
    return w


def build(root=ROOT):
    from .search_targets import scene_world
    atlas=DistrictAtlas(root)
    sf,detail=detail_index(root,atlas.atlas)
    if detail['fingerprint']!=atlas.atlas['fingerprint']:raise ValueError('UHD survey identity mismatch')
    af=Path(root)/'coverage_runs'/'all-scenes-calibration'
    batches=sorted(p for p in af.iterdir() if p.is_dir() and (p/'summary.json').is_file() and
                   all((p/(s+'-points.npz')).is_file() for s in SCENES))
    if not batches:raise ValueError('No complete paired-depth survey')
    af=batches[-1]
    lf=Path(root)/'data'/'scene-ground-probes'/atlas.atlas['version']
    dest=Path(root)/'data'/'scene-ground-review'
    version=time.strftime('%Y%m%d-%H%M%S')+'-'+uuid.uuid4().hex[:6]
    folder=dest/version;folder.mkdir(parents=True)
    entries={}
    for s in SCENES:
        original=scene_world(atlas,s,apply_height_calibration=False)
        apply_calibration(atlas,original,s)
        b=original.bounds;ratio=round(original.resolution/RES)
        def expand(a):return np.repeat(np.repeat(a,ratio,axis=0),ratio,axis=1)
        labels=expand(original.calibration_labels).copy();previous=labels.copy()
        ground=expand(original.ground).astype(np.float32);shape=labels.shape
        report=json.loads((af/(s+'.json')).read_text('utf8'))
        probe=json.loads((lf/(s+'.json')).read_text('utf8'))
        if (report['signature']!=signature(atlas,original) or report['fingerprint']!=detail['fingerprint'] or
            probe['fingerprint']!=detail['fingerprint'] or probe['bounds']!=b or detail['regions'][s]!=b or tuple(probe['shape'])!=shape):
            raise ValueError(s+': evidence is registered to a different scene or grid')
        supplemental=lf/(s+'-refine.json')
        extra=json.loads(supplemental.read_text('utf8')) if supplemental.is_file() else None
        if extra and (extra['bounds']!=b or tuple(extra['shape'])!=shape or extra['fingerprint']!=detail['fingerprint']):
            raise ValueError(s+': exterior refinement is registered to another scene')
        groups=[list(group) for group in probe['groups']]
        if extra:
            for j,gp in enumerate(extra['groups']):groups[j].extend(gp)
        if not all(groups) or any(np.linalg.norm(np.subtract(a[:2],c[:2]))<5.9 for a in groups[0] for c in groups[1]):
            raise ValueError(s+': exterior fit/holdout stations are not independent')
        frames=report['frames']
        if not {'fit','holdout'}=={t['split'] for t in frames} or len({t['stamp'] for t in frames})!=len(frames):
            raise ValueError(s+': archive lacks independent exposures')
        with np.load(af/(s+'-points.npz')) as f:
            fit=archive_levels(f['fit'],b,shape);hold=archive_levels(f['holdout'],b,shape)
        measures=[([],[]) for _ in groups]
        for key in ([s,s+'-refine'] if extra else [s]):
            with np.load(lf/(key+'.npz')) as f:
                for j,(ids,z) in enumerate(measures):
                    ids.append(f['ids'+str(j)]);z.append(f['z'+str(j)])
        left,right=[statistics(np.concatenate(ids),np.concatenate(z),shape,1) for ids,z in measures]
        del measures
        primary=np.full(shape,np.nan,np.float32);ortho=primary.copy()
        top,high,low,precision,rgb=top_surveys(atlas,s,b,shape,detail,sf,(primary,ortho))
        # Retain the existing conservative H wherever neither native survey certifies the column.
        inherited=~np.isfinite(top)&np.isfinite(expand(original.surface))
        top=np.fmax(top, np.where(inherited,expand(original.surface),np.nan)).astype(np.float32)
        offset,alignment=align_exterior(labels,ground,fit,hold,left,right)
        po,pc=align_exterior(labels,ground,fit,hold,primary,primary)
        oo,oc=align_exterior(labels,ground,fit,hold,ortho,ortho)
        primary+=po;ortho+=oo
        left=left+offset;right=right+offset
        verdict,anchor=adjudicate(labels,ground,top,high,low,precision,fit,hold,left,right)
        review_open_ground(labels,ground,primary,ortho,verdict)
        supported=(labels==1)&np.isfinite(top)&np.isfinite(ground)
        top[supported]=np.maximum(top[supported],ground[supported])
        new=(previous==0)&(labels==1);pending=labels==0;checked=previous==0
        errors=np.full(shape,np.nan,np.float32)
        for code,diff in ((2,fit-hold),(3,left-right),(4,np.where(np.isfinite(left),left,right)-fit),(8,primary-ortho)):
            errors[verdict==code]=np.abs(diff[verdict==code])
        if (not np.array_equal(pending,np.isin(verdict,PENDING_CODES)) or
            int(checked.sum())!=int(new.sum()+pending.sum()) or np.any(new&~np.isfinite(errors)) or
            np.any(new&~np.isfinite(top)) or np.any((previous==2)!=(labels==2))):raise ValueError(s+': audit failed')
        counts={name:float(np.count_nonzero(verdict==i)*RES**2) for i,name in enumerate(REASONS)}
        audit=dict(previousPendingArea=float(checked.sum()*RES**2),testedArea=float(checked.sum()*RES**2),
            newlyVerifiedGroundArea=float(new.sum()*RES**2),remainingPendingArea=float(pending.sum()*RES**2),
            candidateArea=float((labels!=2).sum()*RES**2),knownGroundArea=float((labels==1).sum()*RES**2),
            heldoutP95Meters=float(np.percentile(errors[new],95)) if new.any() else None,
            underRaisedSurfaceNewArea=float(np.count_nonzero(new&(top-ground>1.5))*RES**2),
            groundAnchorCells=int(anchor.sum()),reasonArea=counts,overheadFrames=len(frames),
            exteriorFrames=len(probe['frames'])+(len(extra['frames']) if extra else 0),
            refinementFrames=len(extra['frames']) if extra else 0,exteriorStations=list(map(len,groups)),resolution=RES,
            inheritedUpperBoundArea=float(inherited.sum()*RES**2),
            exteriorDatumAlignment=alignment,
            newOverheadAlignment=dict(perspective=pc,orthographic=oc),
            orthophotoResolution=GSD,imagery=rgb_info(rgb,b),missionCoverageCredited=False)
        image=folder/(s+'-2.5cm.png')
        overview=Path(root)/'coverage_runs'/'prediction-imagery'/s/'background.png'
        if write_orthophoto(sf,detail,s,image,overview)!=rgb['validPixels']:
            raise ValueError(s+': orthophoto alpha disagrees with measured depth')
        sig=base_signature(atlas,original)
        np.savez_compressed(folder/(s+'.npz'),ground=ground,top=top,labels=labels,previousLabels=previous,
            verdict=verdict,holdoutError=errors,overheadFit=fit,overheadHoldout=hold,exteriorFit=left,exteriorHoldout=right,exteriorDatumOffset=offset,
            registeredPerspective=primary,registeredOrthographic=ortho,
            inheritedUpperBound=inherited,bounds=np.array(b),signature=sig)
        sources=dict(overhead=str(af.relative_to(root)),exterior=str(lf.relative_to(root)),
            detail=str(sf.relative_to(root)),overheadSha256=file_hash(af/(s+'-points.npz')),
            exteriorSha256=file_hash(lf/(s+'.npz')))
        if extra:sources['exteriorRefinementSha256']=file_hash(lf/(s+'-refine.npz'))
        entries[s]=dict(baseSignature=sig,review=audit,sources=sources,sha256=file_hash(folder/(s+'.npz')),
                        imageSha256=file_hash(image))
        print(s, 'reviewed',audit['testedArea'],'confirmed',audit['newlyVerifiedGroundArea'],'pending',audit['remainingPendingArea'],flush=True)
    catalog=dict(schema=1,atlas=atlas.atlas['version'],fingerprint=detail['fingerprint'],version=version,
        scenes=entries,reasonCodes=dict(enumerate(REASONS)),rowOrder='south-to-north',
        meaning='Exterior geometry calibration; occluded lower surfaces remain pending. No mission observations credited.')
    atomic_json(folder/'report.json',catalog)
    atomic_json(dest/'current.json',catalog)
    return catalog


def rgb_info(rgb,bounds):
    return dict(**rgb,pixelSizeMeters=GSD,
        width=round((bounds[2]-bounds[0])/GSD),height=round((bounds[3]-bounds[1])/GSD),
        validFraction=rgb['validPixels']/rgb['totalPixels'])


if __name__=='__main__':build()

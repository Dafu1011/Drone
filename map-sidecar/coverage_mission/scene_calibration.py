"""Spatially supported ground-height corrections, never a whole-scene guessed offset."""
import hashlib
import json
from pathlib import Path
import numpy as np


def signature(atlas,world):
    return hashlib.sha256(json.dumps(dict(atlas=atlas.atlas['version'],calibration=atlas.signature,
        bounds=world.bounds,resolution=world.resolution),sort_keys=True).encode()).hexdigest()


def apply_calibration(atlas,world,region):
    path=Path(atlas.root)/'data/scene-height-calibration'/(region+'.npz')
    if not path.exists():
        world.metadata['heightCalibration']=dict(status='not_measured');return
    with np.load(path) as data:
        report=json.loads(str(data['report']))
        if report['signature']!=signature(atlas,world):
            world.metadata['heightCalibration']=dict(status='stale');return
        offsets=data['offsets'].copy();supported=data['supported'].copy()
    if offsets.shape!=world.surface.shape or supported.shape!=world.surface.shape:raise ValueError('Invalid Scene calibration geometry')
    supported &= (world.calibration_labels==1)&world.known&np.isfinite(offsets)
    world.ground[supported]+=offsets[supported];world.surface[supported]+=offsets[supported]
    world.points[:,2]=world.ground.ravel();world._inflated.clear()
    world.metadata['heightCalibration']=dict(status='measured',groundCells=int(supported.sum()),
        eligibleGroundCells=int(((world.calibration_labels==1)&world.known).sum()),
        holdoutP95=report['holdoutP95'],createdAt=report['createdAt'],source=str(path),
        scope='measured ground patches only; roofs, hidden terrain and semantic truth are not inferred')


def refine_parked_columns(atlas, region, original, reviewed):
    """Resolve an unknown coarse floor only when the survey verifies its entire area."""
    from .scene_ground_review import FLAT_RETURN_SPREAD, base_signature

    upper = getattr(reviewed, 'reviewed_vertical_upper', None)
    ratio = round(original.resolution / reviewed.resolution)
    if upper is None or ratio < 2:
        return
    h, w = original.surface.shape
    if (not np.isclose(original.resolution, ratio * reviewed.resolution)
            or not np.array_equal(original.bounds, reviewed.bounds) or upper.shape != (h * ratio, w * ratio)):
        return
    # On a previously unknown cell the base survey can store the same
    # quantized return for both ground and top. A separately mapped obstacle
    # or a certified base cell must retain its original upper bound.
    coarse_floor = ((original.calibration_labels == 0) & ~original.known
                    & np.isfinite(original.surface) & (original.surface == original.ground))
    if not coarse_floor.any():
        return
    coarse_top = np.repeat(np.repeat(original.surface, ratio, axis=0), ratio, axis=1)
    version = reviewed.metadata['groundMaskRevision']
    path = Path(atlas.root) / 'data' / 'scene-ground-review' / version / (region + '.npz')
    measurements = ('registeredPerspective', 'registeredOrthographic', 'overheadFit',
                    'overheadHoldout', 'exteriorFit', 'exteriorHoldout')
    with np.load(path) as survey:
        if str(survey['signature']) != base_signature(atlas, original) or not np.array_equal(survey['bounds'], original.bounds):
            raise ValueError(region + ': parked ground review registration mismatch')
        if not set(measurements + ('inheritedUpperBound',)).issubset(survey.files):
            return
        # The reviewed DSM must report exactly the old return. A new high
        # return in any child still blocks the whole coarse cell.
        gap = coarse_top - reviewed.ground
        verified = ((reviewed.calibration_labels == 1) & np.isin(reviewed.ground_verdict, (2, 3, 4))
                    & (reviewed.surface == coarse_top) & (gap > .5) & (gap <= 1.)
                    & ~survey['inheritedUpperBound'])
        low = high = reviewed.ground
        for name in measurements:
            values = survey[name]
            if values.shape != upper.shape:
                raise ValueError(region + ': parked ground measurement grid mismatch')
            low = np.minimum(low, values)
            high = np.maximum(high, values)
    # Require all independent returns in every child of the coarse cell to
    # agree on one level. A hole, curb, or conflicting return blocks the group.
    blocks = (h, ratio, w, ratio)
    highest = high.reshape(blocks).max(axis=(1, 3))
    lowest = low.reshape(blocks).min(axis=(1, 3))
    complete = (coarse_floor & verified.reshape(blocks).all(axis=(1, 3))
                & np.isfinite(highest) & np.isfinite(lowest) & (highest - lowest <= .15))
    missing = np.repeat(np.repeat(complete, ratio, axis=0), ratio, axis=1) & np.isnan(upper)
    bounds = np.repeat(np.repeat(highest + FLAT_RETURN_SPREAD, ratio, axis=0), ratio, axis=1)
    upper[missing] = bounds[missing]


def fit_patches(world,fit_points,check_points,patch_metres=16):
    """Fit and validate on DIFFERENT camera poses, with spatial cell support."""
    w=world;step=max(1,round(patch_metres/w.resolution));width=int(np.ceil(w.w/step))
    def samples(points):
        points=np.asarray(points,float);ij=w.index(points)
        inside=(ij[:,0]>=0)&(ij[:,0]<w.w)&(ij[:,1]>=0)&(ij[:,1]<w.h)
        points=points[inside];ij=ij[inside];ids=ij[:,1]*w.w+ij[:,0]
        residual=points[:,2]-w.ground.ravel()[ids]
        valid=(w.calibration_labels.ravel()[ids]==1)&w.known.ravel()[ids]&np.isfinite(residual)&(np.abs(residual)<3)
        ids=ids[valid];ij=ij[valid];residual=residual[valid]
        # One median per map cell prevents a densely imaged tiny patch from
        # claiming support for a whole calibration block.
        unique,inv=np.unique(ids,return_inverse=True);order=np.argsort(inv);splits=np.r_[0,np.cumsum(np.bincount(inv))]
        medians=np.array([np.median(residual[order[a:b]]) for a,b in zip(splits,splits[1:])])
        patch=(unique//w.w//step)*width+(unique%w.w//step)
        return patch,medians,unique,np.bincount(inv)
    fp,fv,fi,fn=samples(fit_points);cp,cv,ci,cn=samples(check_points)
    offsets=np.zeros(w.surface.shape);supported=np.zeros(w.surface.shape,bool);rows=[];errors=[]
    yy,xx=np.indices(w.surface.shape);patches=(yy//step)*width+xx//step
    for key in np.unique(fp):
        a=fv[fp==key];b=cv[cp==key]
        if len(a)<12 or len(b)<12:continue
        shift=float(np.median(a));residual=np.abs(b-shift);p95=float(np.percentile(residual,95))
        if p95>.4 or np.percentile(np.abs(a-shift),95)>.4:continue
        mask=(patches==key)&(w.calibration_labels==1)&w.known
        offsets[mask]=shift;supported[mask]=True;errors.extend(residual.tolist())
        rows.append(dict(patch=int(key),offset=shift,fitCells=len(a),holdoutCells=len(b),holdoutP95=p95))
    # Preserve genuine local level changes (curbs/steps) instead of rejecting a
    # whole block whose floor is not a single horizontal plane. Require separate
    # camera support and agreement at the SAME XY cell before using its offset.
    joint,a,b=np.intersect1d(fi,ci,return_indices=True)
    stable=(fn[a]>=3)&(cn[b]>=3)&(np.abs(fv[a]-cv[b])<=.2)
    accepted=joint[stable];offsets.ravel()[accepted]=fv[a[stable]];supported.ravel()[accepted]=True
    cell_errors=np.abs(fv[a[stable]]-cv[b[stable]])
    errors.extend(cell_errors.tolist())
    if len(accepted):rows.append(dict(kind='direct_cell_holdout',cells=len(accepted),holdoutP95=float(np.percentile(cell_errors,95))))
    return offsets,supported,rows,float(np.percentile(errors,95)) if errors else None

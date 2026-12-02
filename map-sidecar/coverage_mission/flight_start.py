"""Validate a vertical takeoff at the actual position, without resetting the scene."""
from dataclasses import replace
import numpy as np


def ground_column_height(planner, xy, clearance):
    """Measure the whole vertical footprint, preserving live obstacles and map edges."""
    world = planner.world
    nav = planner.navigation or world
    column = float(nav.sample([xy], clearance)[0])
    reviewed = getattr(world, 'reviewed_vertical_upper', None)
    if reviewed is None or not np.isfinite(column):
        return column
    if nav.resolution != world.resolution or nav.surface.shape != reviewed.shape or not np.array_equal(nav.bounds, world.bounds):
        return column
    i, j = nav.index(xy)
    if column <= nav.ground[j, i] + .5:
        return column
    radius = int(np.ceil(clearance / nav.resolution))
    footprint = np.s_[j-radius:j+radius+1, i-radius:i+radius+1]
    upper = reviewed[footprint]
    if not np.isfinite(upper).all() or not np.array_equal(nav.surface[footprint], world.surface[footprint]):
        return column
    return min(column, float(upper.max()))


def ground_contact_anchor(planner,current,collision):
    """Local height evidence for a confirmed landed vehicle, never a whole-map correction."""
    try:
        nav=planner.navigation or planner.world;i,j=nav.index(current.position[:2])
        if not (0<=i<nav.w and 0<=j<nav.h) or not nav.known[j,i]:return None
        labels=getattr(planner.world,'calibration_labels',None)
        if labels is not None and labels[j,i]!=1:return None
        point=collision.impact_point
        impact=np.array([point.y_val,point.x_val,-point.z_val],float)
        body=collision.position
        contact_pose=np.array([body.y_val,body.x_val,-body.z_val],float)
        ground=float(nav.ground[j,i]);column=ground_column_height(planner,current.position[:2],planner.cfg.clearance)
        # AirSim clears has_collided after a contact update while retaining the
        # timestamped impact. Accept that evidence only at the same landed pose.
        if (int(collision.time_stamp)<=0 or collision.normal.z_val>-.9 or not np.isfinite(impact).all()
            or not np.isfinite(contact_pose).all() or np.linalg.norm(contact_pose-current.position)>.25
            or not np.isfinite([ground,column]).all() or column>ground+.5
            or np.linalg.norm(impact[:2]-current.position[:2])>1.
            or not 0<=current.z-impact[2]<=.75 or abs(impact[2]-ground)>1.5):return None
        return dict(positionENU=current.position.tolist(),impactENU=impact.tolist(),ground=float(impact[2]),
                    mapGround=ground,offset=float(impact[2]-ground),timestamp=int(collision.time_stamp),
                    source='timestamped ground collision at current landed pose',maximumLandingRadius=3.,scope='takeoff/landing point only')
    except (AttributeError,TypeError,ValueError):return None


class TakeoffGroundError(RuntimeError):
    def __init__(self, report):
        self.report = report
        super().__init__(report['message'])


def takeoff_ground_refusal(body_z, ground, column, clearance):
    pose_mismatch = abs(body_z - ground) > 3
    obstacle_conflict = body_z < column - .5
    if not (pose_mismatch or obstacle_conflict):
        return None
    message = (f'起飞前地面校验未通过。机体高度 {body_z:.2f} 米，地面高度 {ground:.2f} 米，'
               f'起点周围 {clearance:g} 米范围内的障碍上界为 {column:.2f} 米。')
    return dict(bodyHeight=float(body_z), groundHeight=float(ground), obstacleUpper=float(column),
                clearance=float(clearance), poseMismatch=bool(pose_mismatch),
                obstacleConflict=bool(obstacle_conflict), message=message)


def takeoff_target(planner,current,height,ground_contact=None):
    planner.cfg.validate()
    if not np.isfinite(height) or not 3<=height<=100:
        raise ValueError('Takeoff height must be 3..100 metres above calibrated ground')
    nav=planner.navigation or planner.world
    i,j=nav.index(current.position[:2])
    if not (0<=i<nav.w and 0<=j<nav.h):
        raise RuntimeError('Current vehicle position is outside the selected Scene ROI; takeoff refused. '
                           'For simulator task initialization, add --start dataset (landed vehicle only).')
    ground=float(nav.ground[j,i]);column=ground_column_height(planner,current.position[:2],planner.cfg.clearance)
    if not np.isfinite([ground,column]).all():
        raise RuntimeError('Takeoff requires a known ground corridor with obstacle clearance')
    if ground_contact is not None:
        measured=float(ground_contact['ground'])
        if (not np.isfinite(measured) or abs(measured-ground)>1.5 or column>ground+.5
            or np.linalg.norm(current.position[:2]-np.asarray(ground_contact['positionENU'][:2]))>.75):
            raise RuntimeError('Ground contact calibration is inconsistent with the takeoff corridor')
        column+=measured-ground;ground=measured
    refusal = takeoff_ground_refusal(current.z, ground, column, planner.cfg.clearance)
    if refusal:
        raise TakeoffGroundError(refusal)
    target=replace(current,z=ground+height)
    if not planner.safe_segment(target.position,target.position):
        raise RuntimeError('Takeoff height violates mission altitude limits or local obstacle clearance')
    return target,ground


def dataset_ground_candidates(planner,initial_ned,height,max_offset=15.):
    """Nearest-first map-validated columns, based only on the public start."""
    from .m1.camera_fov import Pose
    values=np.asarray(initial_ned,float)
    if values.shape!=(6,) or not np.isfinite(values).all():raise ValueError('Invalid dataset initial pose')
    if not np.isfinite(max_offset) or not 0<=max_offset<=25:raise ValueError('Invalid setup offset limit')
    nav=planner.navigation or planner.world;requested=values[[1,0]]
    i,j=nav.index(requested)
    if not (0<=i<nav.w and 0<=j<nav.h):raise RuntimeError('Dataset initial position is outside the selected Scene ROI')
    distances=np.linalg.norm(nav.points[:,:2]-requested,axis=1)
    ids=np.flatnonzero(nav.known.ravel()&(distances<=max_offset))
    ids=ids[np.argsort(distances[ids],kind='stable')]
    candidates=[requested]+[nav.points[k,:2] for k in ids]
    for xy in candidates:
        i,j=nav.index(xy)
        if not nav.known[j,i] or not planner.world.known[j,i]:continue
        labels=getattr(planner.world,'calibration_labels',None)
        if labels is not None and labels[j,i]!=1:continue
        ground=float(nav.ground[j,i]);column=ground_column_height(planner,xy,planner.cfg.clearance)
        if not np.isfinite([ground,column]).all() or column>ground+.5:continue
        pose=Pose(float(xy[0]),float(xy[1]),ground+.5,float(values[5]%360),-45.)
        try:takeoff_target(planner,pose,height)
        except (RuntimeError,ValueError):continue
        airborne=np.array([pose.x,pose.y,ground+height])
        if not planner.safe_segment(airborne,airborne,1. if planner.navigation is not None else 0.):continue
        yield pose,dict(requestedInitialNED=values.tolist(),requestedENU=[float(values[1]),float(values[0]),float(-values[2])],
            plannedGroundENU=pose.position.tolist(),ground=ground,horizontalAdjustmentMetres=round(float(np.linalg.norm(xy-requested)),3),
            maximumAdjustmentMetres=max_offset,takeoffHeight=height,
            altitudePolicy='Calibrated ground plus --takeoff-height; dataset airborne altitude is recorded, not used as ground')


def dataset_ground_start(planner,initial_ned,height,max_offset=15.):
    """Nearest validated takeoff column to the public dataset start, never the target."""
    candidate=next(dataset_ground_candidates(planner,initial_ned,height,max_offset),None)
    if candidate is None:
        raise RuntimeError('No calibrated takeoff corridor within %.1f m of the dataset start; setup refused'%max_offset)
    return candidate


class LandingValidationError(RuntimeError):
    def __init__(self,reason,report):
        self.reason=reason;self.report=dict(report,reason=reason)
        super().__init__('Landing validation: %s; heightSpread=%.3f m (limit 0.250 m), '
                         'groundOffset=%.3f m (limit 1.500 m), samples=%d'%
                         (reason,report['heightSpread'],report['offset'],report['samples']))


def landing_frame_points(pose, camera, rotation, depth, rows=slice(None), columns=slice(None)):
    """Back-project valid depth pixels into ENU for one landing-camera exposure."""
    depth = np.asarray(depth, float)
    if depth.shape != (camera.height, camera.width):
        raise RuntimeError('Unaligned landing depth image')
    patch = depth[rows, columns]
    y, x = np.nonzero(np.isfinite(patch) & (patch > .1) & (patch < camera.max_range))
    pixels = np.stack((x + (columns.start or 0), y + (rows.start or 0), np.ones(x.size)))
    return pose.position[:, None] + rotation.T @ (np.linalg.solve(camera.K, pixels) * patch[y, x])


def landing_ground_from_depth(pose,camera,rotation,depth,map_ground,footprint_xy=None,require_full_footprint=False,
                              *, frame_points=None):
    """Validate a small, flat measured surface directly below the vehicle."""
    depth=np.asarray(depth)
    if depth.shape!=(camera.height,camera.width):raise RuntimeError('Unaligned landing depth image')
    if not np.isfinite(map_ground):raise RuntimeError('Landing reference ground is unknown')
    if rotation[2,2]>-.5:raise RuntimeError('Landing depth camera is not looking downward')
    # The body can tilt while braking. Project the point directly below it.
    footprint=np.asarray(footprint_xy if footprint_xy is not None else pose.position[:2],float)
    projection_ground=min(float(map_ground),pose.z-.5)
    _,_,uv,_,_=camera.project(np.array([[footprint[0],footprint[1],projection_ground]]),pose,rotation)
    cx,cy=uv[0];radius=16
    if not (0<=cx<camera.width and 0<=cy<camera.height):raise RuntimeError('Landing footprint is outside the depth camera')
    # An airborne landing assessment must cover the physical one-metre disk,
    # not a fixed pixel crop that shrinks to a tiny patch at low altitude.
    if require_full_footprint:
        points = frame_points if frame_points is not None else landing_frame_points(pose, camera, rotation, depth)
    else:
        rows = slice(max(0, int(cy)-radius), min(camera.height, int(cy)+radius+1))
        columns = slice(max(0, int(cx)-radius), min(camera.width, int(cx)+radius+1))
        points = landing_frame_points(pose, camera, rotation, depth, rows, columns)
    points=points[:,np.linalg.norm(points[:2]-footprint[:,None],axis=0)<=1.]
    if points.shape[1]<25:raise RuntimeError('Insufficient landing surface depth samples')
    if require_full_footprint:
        delta=points[:2]-footprint[:,None];r=np.linalg.norm(delta,axis=0)
        sectors=np.floor((np.arctan2(delta[1],delta[0])+np.pi)*4/np.pi).astype(int)%8
        if len(np.unique(sectors[(r>=.5)&(r<=1.)]))<8 or not np.any(r<.25):
            raise RuntimeError('Landing footprint is not fully observed')
    z=points[2];ground=float(np.median(z));spread=float(np.percentile(z,90)-np.percentile(z,10))
    report=dict(source='downward AirSim DepthPlanar',ground=ground,mapGround=float(map_ground),
                offset=ground-float(map_ground),samples=len(z),heightSpread=spread,
                maximumHeight=float(np.max(z)),fullFootprint=bool(require_full_footprint),scope='landing footprint only')
    if abs(ground-map_ground)>1.5:raise LandingValidationError('map_height_mismatch',report)
    if spread>.25:raise LandingValidationError('uneven_surface',report)
    return ground,report


def nearby_landing_positions(pose,radius=1.5):
    """Bounded, nearest-first alternatives; these still require map and live checks."""
    offsets=[(x,y) for x in np.arange(-radius,radius+.01,.5) for y in np.arange(-radius,radius+.01,.5)
             if .1<np.hypot(x,y)<=radius]
    return [replace(pose,x=pose.x+x,y=pose.y+y) for x,y in sorted(offsets,key=lambda p:np.hypot(*p))]


def collision_confirms_ground(collision,position,ground):
    """Accept a retained contact event only at the actual current landing footprint."""
    try:
        p=collision.position;q=collision.impact_point
        body=np.array([p.y_val,p.x_val,-p.z_val]);impact=np.array([q.y_val,q.x_val,-q.z_val])
        return bool(int(collision.time_stamp)>0 and collision.normal.z_val<-.9
                    and np.linalg.norm(body-position)<.25 and np.linalg.norm(impact[:2]-position[:2])<1.
                    and 0<=position[2]-impact[2]<.75 and abs(impact[2]-ground)<.5)
    except (AttributeError,TypeError,ValueError):return False

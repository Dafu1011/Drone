"""Calibrate all Scene maps using real RGBD camera probes; the idle vehicle never moves."""
import json
from pathlib import Path
import time
import numpy as np
from scipy.spatial.transform import Rotation
from .scene_calibration import fit_patches,signature
from .surface_coverage import depth_points
from .search_targets import scene_world,task_catalog
from .district import DistrictAtlas,atomic_json
from .recover_control import controller_inventory,assert_no_controller
from .m1.camera_fov import Camera,Pose


def main():
    import fast_rpc
    import airsim
    from mapping import rotation
    from scene_identity import scene_identity
    root=Path(__file__).resolve().parents[1];atlas=DistrictAtlas(root)
    assert_no_controller(controller_inventory(),root)
    c=airsim.MultirotorClient(timeout_value=20)
    if c.isApiControlEnabled() or c.getMultirotorState().landed_state!=airsim.LandedState.Landed:
        raise RuntimeError('Scene calibration requires an idle landed vehicle with API released')
    if scene_identity(c)!=atlas.atlas['fingerprint']:raise RuntimeError('Simulator and atlas differ')
    original=c.simGetCameraInfo('0').pose;vehicle=c.simGetVehiclePose();v=vehicle.position
    origin=np.array([v.x_val,v.y_val,v.z_val]);q=vehicle.orientation
    body=rotation([q.x_val,q.y_val,q.z_val,q.w_val]);initial_ts=int(c.getMultirotorState().timestamp)
    folder=root/'data/scene-height-calibration';folder.mkdir(parents=True,exist_ok=True)
    evidence=root/'coverage_runs/all-scenes-calibration'/time.strftime('%Y%m%d-%H%M%S');evidence.mkdir(parents=True)
    def camera_pose(world_position,world_R):
        current=c.simGetVehiclePose().position
        if c.isApiControlEnabled() or np.linalg.norm(np.array([current.x_val,current.y_val,current.z_val])-origin)>.15:
            raise RuntimeError('Vehicle changed during camera-only calibration')
        offset=body.T@(np.asarray(world_position)-origin);q=Rotation.from_matrix(body.T@world_R).as_quat()
        c.simSetCameraPose('0',airsim.Pose(airsim.Vector3r(*map(float,offset)),airsim.Quaternionr(*map(float,q))))
    def capture(east,north,height):
        target=[north,east,-height];q=airsim.to_quaternion(-np.pi/2,0,0)
        camera_pose(target,rotation([q.x_val,q.y_val,q.z_val,q.w_val]));time.sleep(.15)
        c.simGetImages([airsim.ImageRequest('0',1,True,False)])
        frame=c.simGetImages([airsim.ImageRequest('0',1,True,False)])[0]
        p=frame.camera_position;q=frame.camera_orientation
        if np.linalg.norm(np.array([p.x_val,p.y_val,p.z_val])-target)>.5:raise RuntimeError('Calibration camera did not reach the requested pose')
        if int(frame.time_stamp)<=initial_ts:raise RuntimeError('Stale calibration frame')
        R=np.array([[0,1,0],[0,0,1],[1,0,0.]])@rotation([q.x_val,q.y_val,q.z_val,q.w_val]).T@np.array([[0,1,0],[1,0,0],[0,0,-1.]])
        camera=Camera(frame.width,frame.height,float(c.simGetCameraInfo('0').fov),max_range=180)
        depth=np.asarray(frame.image_data_float,float).reshape(frame.height,frame.width)
        pose=Pose(p.y_val,p.x_val,-p.z_val,0,-90)
        return depth_points(camera,pose,R,depth),dict(positionENU=pose.position.tolist(),stamp=int(frame.time_stamp))
    reports=[]
    try:
        for item in task_catalog(root)['scenes']:
            region=item['id'];w=scene_world(atlas,region,apply_height_calibration=False);b=w.bounds
            fit=[];check=[];frames=[]
            xs=np.linspace(b[0]+min(30,(b[2]-b[0])/2),b[2]-min(30,(b[2]-b[0])/2),max(1,int(np.ceil((b[2]-b[0])/70))))
            ys=np.linspace(b[1]+min(30,(b[3]-b[1])/2),b[3]-min(30,(b[3]-b[1])/2),max(1,int(np.ceil((b[3]-b[1])/70))))
            for y in ys:
                for x in xs:
                    points,frame=capture(x,y,85);fit.append(points);frames.append(dict(**frame,split='fit'))
                    points,frame=capture(x+5,y+5,75);check.append(points);frames.append(dict(**frame,split='holdout'))
            fit=np.concatenate(fit);check=np.concatenate(check)
            offsets,supported,patches,p95=fit_patches(w,fit,check)
            if p95 is None:raise RuntimeError(region+': no validated height patches')
            report=dict(region=region,signature=signature(atlas,w),bounds=w.bounds,resolution=w.resolution,
                        createdAt=time.strftime('%Y-%m-%dT%H:%M:%S'),fingerprint=atlas.atlas['fingerprint'],
                        holdoutP95=p95,groundCells=int(supported.sum()),eligibleGroundCells=int(((w.calibration_labels==1)&w.known).sum()),
                        patches=patches,frames=frames,setupOnly=True,vehicleMoved=False,
                        scope='Separate fit/holdout camera poses; observed ground patches only, no target truth')
            np.savez_compressed(folder/(region+'.npz'),offsets=offsets,supported=supported,report=json.dumps(report))
            np.savez_compressed(evidence/(region+'-points.npz'),fit=fit.astype(np.float32),holdout=check.astype(np.float32))
            atomic_json(evidence/(region+'.json'),report);reports.append(report)
            print('%s: %d/%d ground cells calibrated; holdout p95 %.3f m; %d separate camera probes'%
                  (region,report['groundCells'],report['eligibleGroundCells'],p95,len(frames)),flush=True)
    finally:
        p=original.position;q=original.orientation
        camera_pose([p.x_val,p.y_val,p.z_val],rotation([q.x_val,q.y_val,q.z_val,q.w_val]))
    atomic_json(evidence/'summary.json',dict(scenes=reports,vehicleMoved=False,searchCoverageCredited=False))
    print('Calibration evidence:',evidence,flush=True)


if __name__=='__main__':main()

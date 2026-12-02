"""Replay a recorded collision corridor with a virtual camera; the vehicle stays landed."""
import argparse
import json
import time
from pathlib import Path
import numpy as np
from scipy.spatial.transform import Rotation
from .m1.camera_fov import Camera,Pose
from .recover_control import assert_no_controller,controller_inventory
from .route_guard import corridor_obstacles
from .district import DistrictAtlas
from .search_targets import scene_world,configure_navigation
from .planner import Planner,Config
from types import SimpleNamespace


def main():
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('record',type=Path);p.add_argument('--output',type=Path,required=True)
    args=p.parse_args();data=json.loads(args.record.read_text(encoding='utf-8'))
    if not data.get('flightCollision'):raise ValueError('A recorded flight collision is required')
    start=np.array(data['trail'][-3][:3]);end=np.array(data['trail'][-1][:3]);delta=end-start
    view=Pose(*map(float,start),float(np.degrees(np.arctan2(delta[0],delta[1]))%360),0.)
    import fast_rpc,airsim
    from mapping import rotation
    assert_no_controller(controller_inventory(),Path(__file__).resolve().parents[1])
    c=airsim.MultirotorClient(timeout_value=15)
    if c.isApiControlEnabled() or c.getMultirotorState().landed_state!=airsim.LandedState.Landed:raise RuntimeError('Idle landed simulator required')
    vehicle=c.simGetVehiclePose();original=c.simGetCameraInfo('0').pose
    origin=np.array([vehicle.position.x_val,vehicle.position.y_val,vehicle.position.z_val]);q=vehicle.orientation
    body=rotation([q.x_val,q.y_val,q.z_val,q.w_val]);P=np.array([[0,1,0],[0,0,1],[1,0,0.]])
    T=np.array([[0,1,0],[1,0,0],[0,0,-1.]])
    args.output.mkdir(parents=True,exist_ok=False)
    report=dict(record=str(args.record),cameraOnly=True,creditedToSearch=False,start=start.tolist(),end=end.tolist())
    def set_world(position,matrix):
        v=c.simGetVehiclePose().position
        if c.isApiControlEnabled() or np.linalg.norm(np.array([v.x_val,v.y_val,v.z_val])-origin)>.1:raise RuntimeError('Vehicle state changed')
        offset=body.T@(position-origin);quat=Rotation.from_matrix(body.T@matrix).as_quat()
        for _ in range(4):
            c.simSetCameraPose('0',airsim.Pose(airsim.Vector3r(*map(float,offset)),airsim.Quaternionr(*map(float,quat))))
            actual=c.simGetCameraInfo('0').pose.position
            error=position-np.array([actual.x_val,actual.y_val,actual.z_val]);offset+=body.T@error
            if np.linalg.norm(error)<.015:return
        raise RuntimeError('Camera pose did not settle')
    try:
        set_world(T@start,T@Camera().rotation(view).T@P);time.sleep(.15)
        requests=[airsim.ImageRequest('0',0,False,True),airsim.ImageRequest('0',1,True,False)]
        c.simGetImages(requests);rgb,frame=c.simGetImages(requests);q=frame.camera_orientation;pos=frame.camera_position
        R=P@rotation([q.x_val,q.y_val,q.z_val,q.w_val]).T@T
        pose=Pose(pos.y_val,pos.x_val,-pos.z_val,view.yaw,0.)
        camera=Camera(frame.width,frame.height,c.simGetCameraInfo('0').fov)
        depth=np.asarray(frame.image_data_float).reshape(frame.height,frame.width)
        hits=corridor_obstacles(camera,pose,R,depth,start,end,data['config']['clearance'])
        (args.output/'corridor.png').write_bytes(bytes(rgb.image_data_uint8))
        np.save(args.output/'depth.npy',depth)
        world=scene_world(DistrictAtlas(Path(__file__).resolve().parents[1]),data['search']['task']['region'])
        config=Config(**data['config']);planner=Planner(world,camera,config,view)
        configure_navigation(SimpleNamespace(world=world,planner=planner))
        collision=np.asarray(data['flightCollision']['positionENU'])
        map_blocked=not planner.safe_segment(start,collision,1.)
        report.update(depthBlocked=bool(len(hits)),heightMarginBlocked=map_blocked,
                      heightMargin=config.obstacle_height_margin,obstacleVoxels=len(hits),points=hits.tolist())
        if not (len(hits) or map_blocked):raise AssertionError('Combined guards did not reject the recorded collision corridor')
    except BaseException as exc:
        report['error']=str(exc)
        raise
    finally:
        try:
            q=original.orientation;pos=original.position
            set_world(np.array([pos.x_val,pos.y_val,pos.z_val]),rotation([q.x_val,q.y_val,q.z_val,q.w_val]))
            final=c.simGetCameraInfo('0').pose.position;v=c.simGetVehiclePose().position
            report.update(cameraRestoreError=float(np.linalg.norm(np.array([final.x_val-pos.x_val,final.y_val-pos.y_val,final.z_val-pos.z_val]))),
                          vehicleDisplacement=float(np.linalg.norm(np.array([v.x_val,v.y_val,v.z_val])-origin)),apiControl=c.isApiControlEnabled())
        except Exception as exc:
            report['restoreError']=str(exc)
            raise
        finally:
            (args.output/'report.json').write_text(json.dumps(report,indent=2),encoding='utf-8')
    print(json.dumps({k:v for k,v in report.items() if k!='points'}),flush=True)


if __name__=='__main__':main()

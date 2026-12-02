"""Independent camera-only AirSim checks; never credited to flight/search runs."""
import json,time
from pathlib import Path
from dataclasses import replace
import numpy as np
from scipy.spatial.transform import Rotation
from .district import DistrictAtlas,atomic_json
from .search_targets import scene_world
from .surface_coverage import SurfaceCoverage
from .m1.camera_fov import Camera,Pose
from .mission import Mission
from .planner import Config
from .recover_control import controller_inventory,assert_no_controller


def main():
    import fast_rpc,airsim
    from mapping import rotation
    from scene_identity import scene_identity
    root=Path(__file__).resolve().parents[1];atlas=DistrictAtlas(root)
    assert_no_controller(controller_inventory(),root)
    c=airsim.MultirotorClient(timeout_value=20)
    if c.isApiControlEnabled() or c.getMultirotorState().landed_state!=airsim.LandedState.Landed:
        raise RuntimeError('Camera checks require a landed idle simulator')
    if scene_identity(c)!=atlas.atlas['fingerprint']:raise RuntimeError('Wrong simulator map')
    vehicle=c.simGetVehiclePose();original=c.simGetCameraInfo('0').pose
    origin=np.array([vehicle.position.x_val,vehicle.position.y_val,vehicle.position.z_val])
    q=vehicle.orientation;body=rotation([q.x_val,q.y_val,q.z_val,q.w_val])
    P=np.array([[0,1,0],[0,0,1],[1,0,0.]])
    T=np.array([[0,1,0],[1,0,0],[0,0,-1.]])
    folder=root/'coverage_runs/three-dimensional-acceptance'/time.strftime('%Y%m%d-%H%M%S');folder.mkdir(parents=True)
    report=dict(cameraOnly=True,vehicleMoved=False,creditedToSearch=False,scenes=[],geometryComplete=False)
    def set_world(position,matrix):
        now=c.simGetVehiclePose().position
        if c.isApiControlEnabled() or np.linalg.norm(np.array([now.x_val,now.y_val,now.z_val])-origin)>.1:
            raise RuntimeError('Simulator vehicle changed; stopping camera validation')
        offset=body.T@(position-origin);q=Rotation.from_matrix(body.T@matrix).as_quat()
        for _ in range(3):
            c.simSetCameraPose('0',airsim.Pose(airsim.Vector3r(*map(float,offset)),airsim.Quaternionr(*map(float,q))))
            actual=c.simGetCameraInfo('0').pose.position
            error=position-np.array([actual.x_val,actual.y_val,actual.z_val]);offset+=body.T@error
            if np.linalg.norm(error)<.015:break
        if np.linalg.norm(error)>.03:raise RuntimeError('Camera positioning error')
    try:
        for region in ['Scene1','Scene2','Scene3','Scene4','Scene5','Scene6']:
            started=time.perf_counter();world=scene_world(atlas,region);mission=Mission(world,Config(budget=120))
            surfaces=mission.surface_coverage;m=surfaces.model;b=world.bounds
            # A tall measured edge selected only from the public DSM, not task truth.
            choices=np.flatnonzero((m.kind>=1)&(m.kind<=4)&(m.height>5)&(m.height<45))
            if not len(choices):raise RuntimeError(region+': no facade sample')
            center=np.array([(b[0]+b[2])/2,(b[1]+b[3])/2])
            score=np.linalg.norm(m.points[choices,:2]-center,axis=1)+abs(m.height[choices]-18)*2
            index=choices[np.argmin(score)];focus=m.points[index];normal=m.normals[index]
            views=[Pose(float(focus[0]),float(focus[1]),max(60,float(focus[2]+35)),0,-90)]
            for angle in (0,90,180):
                a=np.radians(angle);direction=np.array([normal[0]*np.cos(a)-normal[1]*np.sin(a),normal[0]*np.sin(a)+normal[1]*np.cos(a)])
                xy=focus[:2]+direction*28;z=max(15.,float(focus[2]));delta=focus-np.array([*xy,z])
                views.append(Pose(float(xy[0]),float(xy[1]),z,float(np.degrees(np.arctan2(delta[0],delta[1]))%360),float(np.degrees(np.arctan2(delta[2],np.linalg.norm(delta[:2]))))))
            rows=[]
            for number,view in enumerate(views):
                requested=np.array([view.y,view.x,-view.z]);cam=Camera()
                set_world(requested,T.T@cam.rotation(view).T@P);time.sleep(.12)
                c.simGetImages([airsim.ImageRequest('0',1,True,False)])
                frames=c.simGetImages([airsim.ImageRequest('0',1,True,False),airsim.ImageRequest('0',0,False,True)])
                frame,rgb=frames;p=frame.camera_position;q=frame.camera_orientation
                R=P@rotation([q.x_val,q.y_val,q.z_val,q.w_val]).T@T
                pose=replace(view,x=p.y_val,y=p.x_val,z=-p.z_val)
                camera=Camera(frame.width,frame.height,float(c.simGetCameraInfo('0').fov));depth=np.asarray(frame.image_data_float).reshape(frame.height,frame.width)
                old=surfaces.face_seen.copy();surfaces.observe(camera,pose,R,depth,number+1,pose)
                assert surfaces.face_seen[old].all()
                (folder/(region+'-'+str(number)+'.png')).write_bytes(bytes(rgb.image_data_uint8))
                metrics=surfaces.public()['metrics'];rows.append(dict(view=pose.public(),timestamp=int(frame.time_stamp),metrics=metrics))
                print(region,'view',number,'known voxels',metrics['surfaceVoxels'],'facade m2',metrics['facadeArea'],flush=True)
            mission.elapsed=len(views);mission.status='complete';mission.reason='camera_only_validation'
            data=mission.public(True);data.update(mode='camera-probe-validation',pose=None,trail=[],cameraOnly=True,creditedToSearch=False)
            data['world']['name']=region+' · 三维相机探针验证（无人机未飞行）'
            atomic_json(folder/(region+'.json'),data)
            report['scenes'].append(dict(region=region,faces=m.n,planningGroups=len(m.group_first),frames=rows,seconds=round(time.perf_counter()-started,2)))
    finally:
        p=original.position;q=original.orientation
        set_world(np.array([p.x_val,p.y_val,p.z_val]),rotation([q.x_val,q.y_val,q.z_val,q.w_val]))
        final=c.simGetCameraInfo('0').pose.position;v=c.simGetVehiclePose().position
        report.update(cameraRestoreError=float(np.linalg.norm(np.array([final.x_val-p.x_val,final.y_val-p.y_val,final.z_val-p.z_val]))),
                      vehicleDisplacement=float(np.linalg.norm(np.array([v.x_val,v.y_val,v.z_val])-origin)),apiControl=c.isApiControlEnabled())
        atomic_json(folder/'summary.json',report)
    print('Evidence:',folder,flush=True)

if __name__=='__main__':main()

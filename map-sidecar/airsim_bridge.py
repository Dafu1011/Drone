"""Read-only AirSim mapping bridge; telemetry and image acquisition use separate RPC clients."""
import fast_rpc
import argparse,base64,json,time,urllib.request,io,socket,uuid,threading
from pathlib import Path
import numpy as np
from PIL import Image
from mapping import project
from scene_identity import scene_identity
from local_http import post
ROOT=Path(__file__).resolve().parent

def main():
    p=argparse.ArgumentParser();p.add_argument('--scene-id',default='embodiedcity-local-ned-v1');p.add_argument('--vehicle',default='');p.add_argument('--port',type=int,default=41451);p.add_argument('--camera',default='bottom_center');p.add_argument('--frame-interval',type=float,default=2);a=p.parse_args()
    lock=socket.socket(socket.AF_INET,socket.SOCK_STREAM)
    try:lock.bind(('127.0.0.1',8766));lock.listen(1)
    except OSError:raise SystemExit('Mapping bridge already running on port 8766')
    import airsim
    context={'run':None};stop=threading.Event()
    def images():
        client=None;run=None;last_stamp=None
        while not stop.is_set():
            current=context['run']
            if current is None:stop.wait(1);continue
            try:
                if client is None or current!=run:
                    client=airsim.VehicleClient(port=a.port,timeout_value=20);run=current;last_stamp=None
                rgb,dep=client.simGetImages([airsim.ImageRequest(a.camera,0,False,True),airsim.ImageRequest(a.camera,1,True,False)],vehicle_name=a.vehicle)
                if min(rgb.width,dep.width)<=0:raise RuntimeError('Empty camera response')
                if int(dep.time_stamp)==last_stamp:stop.wait(a.frame_interval);continue
                last_stamp=int(dep.time_stamp)
                info=client.simGetCameraInfo(a.camera,vehicle_name=a.vehicle)
                color=np.array(Image.open(io.BytesIO(bytes(rgb.image_data_uint8))).convert('RGB'))
                if color.shape[:2]!=(dep.height,dep.width):color=np.array(Image.fromarray(color).resize((dep.width,dep.height)))
                depth=np.array(dep.image_data_float,dtype=float).reshape(dep.height,dep.width)
                cp,cq=dep.camera_position,dep.camera_orientation
                pose=[cp.x_val,cp.y_val,cp.z_val];quat=[cq.x_val,cq.y_val,cq.z_val,cq.w_val]
                points=project(depth,color,pose,quat,float(info.fov),stride=8)
                if current==context['run']:
                    result=post('frame',{'sceneId':a.scene_id,'runId':run,'timestamp':time.time()*1000,'simTimestamp':int(dep.time_stamp)//1000000,'points':points,'camera':{'name':a.camera,'positionNED':pose,'quaternionNED':quat,'fov':float(info.fov),'width':dep.width,'height':dep.height},'image':base64.b64encode(bytes(rgb.image_data_uint8)).decode()})
                    print('FRAME',len(points),'MAP CELLS',result.get('cells'),flush=True)
            except Exception as exc:print('CAMERA ERROR',exc,flush=True);client=None
            stop.wait(a.frame_interval)
    worker=threading.Thread(target=images,daemon=True);worker.start();client=None
    try:
        while True:
            try:
                if client is None:
                    client=airsim.MultirotorClient(port=a.port,timeout_value=5)
                    if not client.ping():raise RuntimeError('AirSim ping failed')
                    state=client.getMultirotorState(vehicle_name=a.vehicle);pos=state.kinematics_estimated.position
                    scene={'id':a.scene_id,'name':'EmbodiedCity · 真实深度表面地图','coordinateSystem':'ENU_METERS','bounds':[pos.y_val-400,pos.x_val-400,pos.y_val+400,pos.x_val+400],'buildings':[],'roads':[],'source':'AirSim depth projection','geometryStatus':'incremental surface samples; building footprints unavailable','heightReference':'AirSim local origin; elevation is not building height','semanticStatus':'unavailable','gpsStatus':'simulated origin; not verified geographic registration'}
                    existing=ROOT/'data'/'scene.json'
                    if existing.exists():
                        old=json.loads(existing.read_text(encoding='utf-8-sig'))
                        if old.get('id')==a.scene_id:scene=old
                    scene['fingerprint']=scene_identity(client)
                    post('scene',scene);run_id=str(uuid.uuid4());print('CONNECTED',a.scene_id,flush=True)
                state=client.getMultirotorState(vehicle_name=a.vehicle);pos=state.kinematics_estimated.position;q=state.kinematics_estimated.orientation
                yaw=np.degrees(np.arctan2(2*(q.w_val*q.z_val+q.x_val*q.y_val),1-2*(q.y_val*q.y_val+q.z_val*q.z_val)))%360
                data={'sceneId':a.scene_id,'x':pos.y_val,'y':pos.x_val,'z':-pos.z_val,'yaw':float(yaw),'timestamp':time.time()*1000,'simTimestamp':int(state.timestamp)//1000000,'runId':run_id,'vehicle':a.vehicle or 'default','coverageReady':False}
                gps=state.gps_location
                if all(np.isfinite(v) for v in (gps.latitude,gps.longitude,gps.altitude)):data['gps']={'latitude':gps.latitude,'longitude':gps.longitude,'altitude':gps.altitude}
                post('telemetry',data);context['run']=run_id;time.sleep(.15)
            except Exception as exc:
                print('DISCONNECTED',str(exc),flush=True);context['run']=None;client=None;time.sleep(2)
    except KeyboardInterrupt:stop.set();worker.join(timeout=2)

if __name__=='__main__':main()


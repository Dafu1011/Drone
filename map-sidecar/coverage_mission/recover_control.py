"""Recover a recorded, abandoned simulator landing without starting a search."""
from contextlib import contextmanager
import hashlib
import json
import os
from pathlib import Path
import re
import subprocess
import threading
import time
from types import SimpleNamespace

import numpy as np

from .live_feed import LivePublisher,atomic
from .result_report import build_result,save_result,format_result


def recovery_record(root,now=None):
    root=Path(root);now=time.time() if now is None else now
    index=json.loads((root/'coverage_runs/cli-live/latest.json').read_text(encoding='utf-8'))
    identifier=index.get('id','')
    if not re.fullmatch(r'[A-Za-z0-9_-]{1,100}',identifier):raise RuntimeError('Invalid previous mission ID')
    if now-float(index.get('updatedAt',now))<45:
        raise RuntimeError('Previous task is still publishing; retry landing in its original terminal with Ctrl+C')
    path=root/'coverage_runs/search'/(identifier+'.json')
    data=json.loads(path.read_text(encoding='utf-8'))
    if data.get('id')!=identifier or data.get('mode')!='live-control':
        raise RuntimeError('Recovery requires a matching recorded live flight')
    if data.get('status') not in ('complete','stopped','error') or data.get('search',{}).get('outcome')=='searching':
        raise RuntimeError('Search has not ended; recovery will not interrupt it')
    if data.get('landing',{} ) and data['landing'].get('apiControl') is False:
        raise RuntimeError('Previous task already released API control; no landing recovery is needed')
    if index.get('phase') not in ('landing','landing_failed') and not data.get('finalResult',{}).get('landingError'):
        raise RuntimeError('Previous task has no unresolved landing record')
    return path,data,index


def readonly_bridge(command,root):
    # Match the actual script argument, never a script name inside python -c.
    tokens=[a or b for a,b in re.findall(r'"([^"]*)"|(\S+)',command or '')]
    args=tokens[1:]
    while args and args[0] in ('-u','-B'):args=args[1:]
    return bool(args and os.path.normcase(os.path.abspath(args[0]))==
                os.path.normcase(str((Path(root)/'airsim_bridge.py').resolve())))


def assert_no_controller(rows,root,pid=None):
    pid=os.getpid() if pid is None else pid
    for row in rows:
        if int(row['pid'])==pid:continue
        if readonly_bridge(row.get('command',''),root):continue
        raise RuntimeError('Another possible flight controller is running (PID %s); recovery refused. '
                           'Finish that controller before using --recover.'%row['pid'])


def controller_inventory(port=41451):
    """Fail closed if Windows cannot enumerate RPC clients and flight processes."""
    if os.name!='nt':raise RuntimeError('Automatic abandoned-controller checks currently require Windows')
    script=r'''
$ErrorActionPreference='Stop'
[Console]::OutputEncoding=[System.Text.Encoding]::UTF8
$connections=@(Get-NetTCPConnection | Where-Object {$_.State -eq 'Established' -and $_.RemotePort -eq PORT})
$owners=@($connections | ForEach-Object {$_.OwningProcess})
$processes=@(Get-CimInstance Win32_Process)
$rows=@($processes | Where-Object {
  $owners -contains $_.ProcessId -or
  ($_.Name -match '^python(w)?\.exe$' -and $_.CommandLine -match 'search_main\.py|coverage_mission\.search_cli|recover_[^ ]*\.py')
} | ForEach-Object {[pscustomobject]@{pid=$_.ProcessId;command=$_.CommandLine}})
foreach($owner in $owners){if(-not ($processes.ProcessId -contains $owner)){throw 'RPC owner disappeared during inspection; retry'}}
ConvertTo-Json -InputObject $rows -Depth 3 -Compress
'''.replace('PORT',str(int(port)))
    result=subprocess.run(['powershell.exe','-NoProfile','-NonInteractive','-Command',script],
                          capture_output=True,encoding='utf-8-sig',timeout=20,
                          creationflags=subprocess.CREATE_NO_WINDOW)
    if result.returncode:raise RuntimeError('Cannot verify flight controller ownership: '+result.stderr.strip())
    rows=json.loads(result.stdout)
    if not isinstance(rows,list):raise RuntimeError('Invalid controller inventory')
    return rows


@contextmanager
def recovery_lock(folder):
    import msvcrt
    folder.mkdir(parents=True,exist_ok=True)
    with (folder/'recovery.lock').open('a+b') as stream:
        stream.seek(0,2)
        if stream.tell()==0:stream.write(b'0');stream.flush()
        stream.seek(0)
        try:msvcrt.locking(stream.fileno(),msvcrt.LK_NBLCK,1)
        except OSError as exc:raise RuntimeError('Another landing recovery is already running') from exc
        try:yield
        finally:stream.seek(0);msvcrt.locking(stream.fileno(),msvcrt.LK_UNLCK,1)


def validate_pose(data,pose,planner):
    last=data.get('landingRecoveryPose') or data.get('pose',{});xyz=np.array([last.get(k,np.nan) for k in ('x','y','z')],float)
    if not np.isfinite(xyz).all() or np.linalg.norm(pose.position-xyz)>3:
        raise RuntimeError('Vehicle no longer matches the abandoned task position; recovery refused')
    if not planner.safe_segment(pose.position,pose.position):
        raise RuntimeError('Recorded recovery location fails map/altitude clearance checks')


def validate_recovery_pose(data,pose,planner,adapter):
    """Also accept a stopped, measured near-ground descent in the recorded column.

    A failed landing may already have descended far below the search's last
    pose. Cruise clearance is inappropriate there; require the same XY column,
    known ground and fresh depth before adopting that specific landing instead.
    Controller/lease/record ownership checks remain in recover_previous.
    """
    try:
        validate_pose(data,pose,planner)
        return None
    except RuntimeError as original:
        last=data.get('landingRecoveryPose') or data.get('pose',{})
        xyz=np.array([last.get(k,np.nan) for k in ('x','y','z')],float)
        if (not np.isfinite(xyz).all() or not np.isfinite(pose.position).all() or
            np.linalg.norm(pose.position[:2]-xyz[:2])>.25 or pose.z>xyz[2]+.1):raise original
        ground=adapter._landing_map_ground(pose)
        if ground is None or not np.isfinite(ground) or abs(pose.z-ground)>.75:raise original
        state=adapter.client.getMultirotorState(vehicle_name=adapter.vehicle)
        v=state.kinematics_estimated.linear_velocity
        speed=np.linalg.norm([v.x_val,v.y_val,v.z_val])
        if not np.isfinite(speed) or speed>.1:raise original
        measured,report=adapter._measure_landing(pose,ground)
        if not np.isfinite(measured) or not 0<=pose.z-measured<=1.:raise original
        return dict(reason='interrupted_near_ground_descent',recordedENU=xyz.tolist(),
                    actualENU=pose.position.tolist(),groundMeasurement=report)


def search_hash(data):
    return hashlib.sha256(json.dumps({k:data.get(k) for k in
        ('search','metrics','trail','events','states','firstSeen','lastSeen','sampleCounts')},sort_keys=True).encode()).hexdigest()


class RecoveryMission:
    def __init__(self,data,adapter,path):
        self.data=data;self.id=data['id'];self.adapter=adapter;self.path=path
        self.world=SimpleNamespace(public=lambda:data['world']);self.final_result=None;self.final_landing=None

    def public(self,full=False):
        result=dict(self.data,landingDiagnostics=self.adapter.landing_diagnostics,landingRecovery=self.adapter.landing_recovery)
        if self.final_result is not None:result['finalResult']=self.final_result
        if self.final_landing is not None:result['landing']=self.final_landing
        if not full:result={k:v for k,v in result.items() if k not in ('world','events','controlTelemetry','firstSeen','lastSeen','sampleCounts')}
        return result

    def save(self,folder):
        atomic(self.path,self.public(True));return self.path


def return_for_landing(adapter,planner,home,publisher):
    """Recovery-only flight to the recorded takeoff point, without search credit."""
    from .m1.camera_fov import Pose
    from .route_guard import ObservedObstacle,add_obstacles
    deadline=time.monotonic()+300.;replans=0
    while time.monotonic()<deadline:
        current=adapter.vehicle_pose()
        if np.linalg.norm(current.position-home.position)<.75:return
        path=planner.path(current.position,home.position)
        if not path:raise RuntimeError('No verified recovery route to recorded home')
        try:
            for a,b in zip(path,path[1:]):
                delta=np.asarray(b)-a;duration=planner.travel_time([a,b]);n=max(1,int(np.ceil(duration/2.)))
                yaw=float(np.degrees(np.arctan2(delta[0],delta[1]))%360)
                for i in range(1,n+1):
                    if time.monotonic()>deadline:raise RuntimeError('Recovery return deadline exceeded')
                    xyz=np.asarray(a)+delta*i/n;target=Pose(*map(float,xyz),yaw,-25.)
                    if not planner.safe_segment(adapter.vehicle_pose().position,target.position):
                        raise RuntimeError('Recovery route failed current-position clearance check')
                    adapter.move(target,duration/n,max(8.,duration/n*2+3))
                    publisher.publish('landing')
        except ObservedObstacle as exc:
            add_obstacles(planner,exc.points);replans+=1
            if replans>=12:raise RuntimeError('Repeated obstacles on recovery return')
    raise RuntimeError('Recovery return deadline exceeded')


def recover_previous(root,vehicle='',camera='0',shutdown=None):
    from .airsim_adapter import AirSimAdapter
    from .district import DistrictAtlas
    from .search_targets import scene_world,configure_navigation
    from .planner import Planner,Config
    from .m1.camera_fov import Camera
    from .search_cli import record_landing_failure
    root=Path(root);folder=root/'coverage_runs/landing-recovery'
    with recovery_lock(folder):
        path,data,index=recovery_record(root)
        assert_no_controller(controller_inventory(),root)
        region=data['search']['task']['region']
        world=scene_world(DistrictAtlas(root),region)
        adapter=AirSimAdapter(world,vehicle=vehicle,camera=camera,control=False)
        if adapter.client.simIsPause():raise RuntimeError('Simulator is paused; resume it before landing recovery')
        if not adapter.client.isApiControlEnabled(vehicle_name=vehicle):
            raise RuntimeError('API control is already released; no abandoned controller to recover')
        lease=json.loads(adapter.lease_path.read_text(encoding='utf-8'))
        if (lease.get('vehicle')!=vehicle or lease.get('port')!=adapter.port or
            lease.get('reason')!='coverage-owned hover; do not disable API while airborne' or
            not -60<=index['updatedAt']-lease.get('created',0)<=3600):
            raise RuntimeError('No matching previous coverage-controller lease; recovery refused')
        pose=adapter.vehicle_pose();cfg=Config(**data['config']);cfg.validate()
        planner=Planner(world,Camera(),cfg,pose)
        configure_navigation(SimpleNamespace(world=world,planner=planner))
        adapter.landing_planner=planner
        adapter.ground_contact_anchor=data.get('flightStartup',{}).get('groundContactCalibration')
        near_ground=validate_recovery_pose(data,pose,planner,adapter)
        landing_home=None
        try:adapter._landing_map_ground(pose)
        except RuntimeError:
            from .m1.camera_fov import Pose
            first=data['trail'][0]
            landing_home=Pose(*map(float,first[:3]),float(first[4]),-25.)
            adapter._landing_map_ground(landing_home)
            if not planner.path(pose.position,landing_home.position):
                raise RuntimeError('Local landing ground is unverified and no safe route to recorded home exists')
        stamp=time.strftime('%Y%m%d-%H%M%S');audit_path=folder/(data['id']+'-'+stamp+'.json')
        backup=folder/(data['id']+'-'+stamp+'-before.json');atomic(backup,data)
        before=search_hash(data)
        audit=dict(mission=data['id'],region=region,task=data['search']['task']['id'],beforeHash=before,
            previousLandingError=data.get('finalResult',{}).get('landingError'),startENU=pose.position.tolist(),
            afterMissionOnly=True,teleportUsed=False,backup=str(backup),status='preparing',nearGroundRecovery=near_ground)
        if landing_home is not None:audit['returnForLanding']=landing_home.public()
        atomic(audit_path,audit)
        # Check ownership again immediately before starting a new hover loop.
        assert_no_controller(controller_inventory(adapter.port),root)
        current_index=json.loads((root/'coverage_runs/cli-live/latest.json').read_text(encoding='utf-8'))
        if current_index!=index:raise RuntimeError('Previous task changed during recovery preparation; retry refused')
        pose=adapter.vehicle_pose();validate_recovery_pose(data,pose,planner,adapter)
        lease.update(consumed=True,ownerPID=os.getpid(),recoveryMission=data['id'])
        atomic(adapter.lease_path,lease)
        mission=RecoveryMission(data,adapter,path);publisher=LivePublisher(root,mission)
        adapter.previous_camera=adapter.client.simGetCameraInfo(camera,vehicle_name=vehicle).pose
        if shutdown:shutdown.cleanup()
        adapter.control=True;adapter.position_deadband=.05;adapter._start_control_worker(pose)
        print('Recovery: %s / %s; abandoned controller checked; landing from %.2f m ENU. No search or scene setup.'%
              (region,data['search']['task']['id'],pose.z),flush=True)
        landing=None;errors=[]
        try:
            while landing is None:
                publisher.publish('landing',True)
                heartbeat=threading.Event()
                def publish():
                    while not heartbeat.wait(3):publisher.publish('landing')
                worker=threading.Thread(target=publish,daemon=True);worker.start()
                try:
                    if landing_home is not None:
                        print('Recovery: local landing ground unverified; returning along a checked route to recorded home.',flush=True)
                        return_for_landing(adapter,planner,landing_home,publisher);landing_home=None
                    landing=adapter.land(progress=lambda message:print(message,flush=True))
                except (Exception,KeyboardInterrupt) as exc:
                    message=str(exc) or 'Landing recovery interrupted; hover retained'
                    checkpoint=adapter.vehicle_pose().public()
                    mission.data['landingRecoveryPose']=checkpoint
                    audit.update(status='landing_failed',error=message,landingRecoveryPose=checkpoint);atomic(audit_path,audit)
                    record_landing_failure(mission,publisher,path.parent,region=region,task=data['search']['task']['id'],
                        budget=cfg.budget,error=None,landing_error=message,recording_errors=errors,record=path)
                finally:heartbeat.set();worker.join(timeout=4)
                if landing is None:
                    print('Recovery hover retained. Ctrl+C retries landing in this terminal.',flush=True)
                    while True:
                        try:
                            if shutdown:shutdown.retry_wait()
                            time.sleep(1)
                            if shutdown:shutdown.cleanup()
                            publisher.publish('landing_failed')
                        except KeyboardInterrupt:
                            if shutdown:shutdown.cleanup()
                            break
            mission.final_landing=landing
            mission.final_result=build_result(mission.public(),landing=landing,record=path)
            audit.update(status='landed',landing=landing,searchDataUnchanged=before==search_hash(mission.public(True)),
                         afterHash=search_hash(mission.public(True)),controlTelemetry=adapter.motion_trace)
            atomic(audit_path,audit)
            mission.data['abandonedLandingRecovery']=dict(audit=str(audit_path),previousLandingError=audit['previousLandingError'],
                                                         afterMissionOnly=True,searchDataUnchanged=audit['searchDataUnchanged'])
            mission.save(path.parent);save_result(mission.final_result,path.parent);publisher.finish(landing)
            print(format_result(mission.final_result),flush=True)
            print('Recovery complete: ground contact confirmed, disarmed, API control released. You can start the next task.',flush=True)
            print('Recovery audit:',audit_path,flush=True)
            return audit
        finally:
            # A recording failure must not terminate an airborne hover controller.
            if landing is None:
                adapter.hold()
                print('Recovery unresolved; retaining hover controller.',flush=True)
                while adapter.control_worker and adapter.control_worker.is_alive():
                    try:adapter.control_worker.join(timeout=1)
                    except KeyboardInterrupt:pass

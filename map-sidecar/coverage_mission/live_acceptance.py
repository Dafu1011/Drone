"""Explicit real-simulator setup and evidence capture. Setup displacement is never flight evidence."""
import argparse
import io
import json
from pathlib import Path
import time
import uuid
import numpy as np
from PIL import Image
from .district import DistrictAtlas,atomic_json

ROOT=Path(__file__).resolve().parents[1]
OUT=ROOT/'coverage_runs/district01-live'

def prepare():
    import fast_rpc,airsim
    from scene_identity import scene_identity
    atlas=DistrictAtlas(ROOT);c=airsim.MultirotorClient(port=41451,timeout_value=20)
    if not c.ping():raise RuntimeError('AirSim unavailable')
    if c.isApiControlEnabled():raise RuntimeError('Existing flight controller owns API')
    if scene_identity(c)!=atlas.meta['fingerprint']:raise RuntimeError('Scene mismatch')
    initial=c.getMultirotorState().kinematics_estimated.position
    start=[-4185.,6370.,35.];z,ground,labels=atlas.query([start[:2]])
    if labels[0]!=1 or not np.isfinite(z[0]) or start[2]<z[0]+10:raise RuntimeError('Selected start is not supported ground')
    OUT.mkdir(parents=True,exist_ok=True)
    atomic_json(OUT/'setup.json',dict(startENU=start,previousNED=[initial.x_val,initial.y_val,initial.z_val],
        setupOnly=True,setupDisplacementExcludedFromFlight=True,fingerprint=atlas.meta['fingerprint'],groundLabel=int(labels[0])))
    c.reset();c.simPause(True)
    try:
        c.enableApiControl(True);c.armDisarm(True)
        c.simSetVehiclePose(airsim.Pose(airsim.Vector3r(start[1],start[0],-start[2]),airsim.to_quaternion(0,0,0)),True)
        c.simSetCameraPose('0',airsim.Pose(airsim.Vector3r(),airsim.to_quaternion(-np.pi/3,0,0)))
        c.simPause(False)
        # Allow ground contact to settle before arming; teleport is setup only.
        c.simSetVehiclePose(airsim.Pose(airsim.Vector3r(start[1],start[0],-.55),airsim.to_quaternion(0,0,0)),True)
        time.sleep(2);c.armDisarm(True);c.takeoffAsync(timeout_sec=12).join()
        c.moveToZAsync(-35,3,timeout_sec=25).join();c.hoverAsync().join()
        s=c.getMultirotorState();p=s.kinematics_estimated.position
        result=dict(positionENU=[p.y_val,p.x_val,-p.z_val],landed=s.landed_state,collision=c.simGetCollisionInfo().has_collided,
                    setupOnly=True,simTimestamp=int(s.timestamp))
        atomic_json(OUT/'prepared.json',result);print(result,flush=True)
        if s.landed_state!=airsim.LandedState.Flying or abs(p.z_val+35)>2:raise RuntimeError('Failed to reach airborne start')
        atomic_json(OUT/'control-lease.json',dict(created=time.time(),port=41451,vehicle='',consumed=False,token=uuid.uuid4().hex,reason='acceptance setup handoff'))
    finally:c.simPause(False)

def capture(label='before'):
    import fast_rpc,airsim
    from mapping import rotation
    atlas=DistrictAtlas(ROOT);c=airsim.MultirotorClient(port=41451,timeout_value=20)
    rgb,dep=c.simGetImages([airsim.ImageRequest('0',0,False,True),airsim.ImageRequest('0',1,True,False)])
    OUT.mkdir(parents=True,exist_ok=True);(OUT/(label+'-camera.png')).write_bytes(bytes(rgb.image_data_uint8))
    info=c.simGetCameraInfo('0');d=np.asarray(dep.image_data_float,np.float32).reshape(dep.height,dep.width)
    yy,xx=np.mgrid[0:dep.height:3,0:dep.width:3];axial=d[yy,xx];f=dep.width/(2*np.tan(np.radians(info.fov)/2))
    local=np.stack([axial,(xx-(dep.width-1)/2)*axial/f,(yy-(dep.height-1)/2)*axial/f],axis=-1)
    p,q=dep.camera_position,dep.camera_orientation;R=rotation([q.x_val,q.y_val,q.z_val,q.w_val])
    ned=local.reshape(-1,3)@R.T+np.array([p.x_val,p.y_val,p.z_val]);enu=ned[:,[1,0,2]];enu[:,2]*=-1
    valid=np.isfinite(enu).all(axis=1)&(axial.ravel()>.1)&(axial.ravel()<180)
    enu=enu[valid];surface,ground,labels=atlas.query(enu[:,:2]);selected=(labels==1)&np.isfinite(ground)&(np.abs(enu[:,2]-ground)<4)
    residual=enu[selected,2]-ground[selected]
    # Deterministic disjoint samples for fitting and holdout validation.
    fitting=residual[::2];holdout=residual[1::2]
    offset=float(np.median(fitting)) if len(fitting) else None
    report=dict(label=label,simTimestamp=int(dep.time_stamp),cameraNED=[p.x_val,p.y_val,p.z_val],width=dep.width,height=dep.height,
        validDepthSamples=int(valid.sum()),groundCorrespondences=int(selected.sum()),fitSamples=len(fitting),holdoutSamples=len(holdout),
        verticalOffset=offset,medianAbsoluteHoldoutError=float(np.median(np.abs(holdout-offset))) if len(holdout) else None,
        p95AbsoluteHoldoutError=float(np.percentile(np.abs(holdout-offset),95)) if len(holdout) else None,
        absoluteP95BeforeFit=float(np.percentile(np.abs(residual),95)) if len(residual) else None,
        semanticsVerified=False,scope='visible ground-candidate correspondences only; not whole-district semantic accuracy')
    np.savez_compressed(OUT/(label+'-depth.npz'),depth=d,position=np.array([p.x_val,p.y_val,p.z_val]),quaternion=np.array([q.x_val,q.y_val,q.z_val,q.w_val]),fov=info.fov)
    atomic_json(OUT/(label+'-calibration.json'),report);print(report,flush=True)
    if label in ('before','airborne') and len(holdout)>100 and report['p95AbsoluteHoldoutError']<.4:
        corrections={}
        for tile in atlas.meta['tiles']:
            x,y,X,Y=tile['coreBounds'];inside=(enu[:,0]>=x)&(enu[:,0]<X)&(enu[:,1]>=y)&(enu[:,1]<Y)&selected
            values=enu[inside,2]-ground[inside]
            if len(values)>=200:
                fit=values[::2];check=values[1::2];shift=float(np.median(fit));p95=float(np.percentile(np.abs(check-shift),95))
                old=atlas.offsets.get('tiles',{}).get(tile['id'],{}).get('offset',0)
                if p95<.4:corrections[tile['id']]=dict(offset=old+shift,fitSamples=len(fit),holdoutSamples=len(check),p95=p95)
        if corrections:
            atomic_json(atlas.folder/'live-offsets.json',dict(atlasVersion=atlas.meta['atlasVersion'],fingerprint=atlas.meta['fingerprint'],tiles=corrections,source=label,simTimestamp=int(dep.time_stamp)))
    return report


def finalize():
    from urllib.request import build_opener,ProxyHandler
    opener=build_opener(ProxyHandler({}))
    state=json.load(opener.open('http://127.0.0.1:8770/api/coverage/state',timeout=10))
    if state.get('workerActive'):raise RuntimeError('Wait for the real flight to finish before finalizing')
    mission=json.load(opener.open('http://127.0.0.1:8770/api/coverage/export',timeout=20))
    if mission['mode']!='live-control':raise RuntimeError('Actual continuous flight evidence is required')
    atomic_json(OUT/'mission.json',mission)
    after=capture('after')
    trace=np.asarray(mission['controlTelemetry'],dtype=float);frames=mission.get('sensorFrames',[])
    delta=np.diff(trace[:,:3],axis=0);dt=np.diff(trace[:,4]);length=float(np.linalg.norm(delta,axis=1).sum())
    horizontal=float(np.linalg.norm(delta[:,:2],axis=1).sum())
    speeds=np.linalg.norm(delta,axis=1)/np.maximum(dt,.001)
    return_error=float(np.linalg.norm(trace[-1,:3]-trace[0,:3])) if len(trace) else float('inf')
    stamps=[f['timestamp'] for f in frames]
    atlas=DistrictAtlas(ROOT);ids=np.asarray(mission['fineCells']);width=round((atlas.meta['bounds'][2]-atlas.meta['bounds'][0])/.5)
    points=np.column_stack((atlas.meta['bounds'][0]+(ids%width+.5)*.5,atlas.meta['bounds'][1]+(ids//width+.5)*.5))
    current_labels=atlas.query(points)[2]
    criteria=dict(realControl=mission['mode']=='live-control',completed=mission['status']=='complete',
        noFlightCollision=mission.get('flightCollision') is None,
        withinBudget=mission['metrics']['elapsed']<=mission['metrics']['budget']+1,
        returnWithin3m=return_error<3,continuousMovement=horizontal>=20 and (len(speeds)>0 and float(speeds.max())<10),
        uniqueDepthFrames=len(stamps)>=10 and len(set(stamps))==len(stamps),
        depthConfirmedArea=mission['metrics']['coveredArea']>=1000,observedCellsRemainGround=bool(np.all(current_labels==1)),
        independentGroundCheck=after['groundCorrespondences']>=200 and after['absoluteP95BeforeFit'] is not None and after['absoluteP95BeforeFit']<.4)
    report=dict(schema=1,status='passed' if all(criteria.values()) else 'failed',criteria=criteria,
        missionId=mission['id'],reason=mission['reason'],metrics=mission['metrics'],
        summary=dict(realFrames=len(frames),elapsed=mission['metrics']['elapsed'],budget=mission['metrics']['budget'],
            actualDistance=round(length,2),horizontalDistance=round(horizontal,2),coveredArea=mission['metrics']['coveredArea'],
            districtCoveragePercent=round(mission['metrics']['coverage']*100,5),returnError=round(return_error,3),
            groundValidationP95=after['absoluteP95BeforeFit'],noFlightCollision=criteria['noFlightCollision']),
        map=dict(region='District01',area=6720000,nativeImageResolution=.1,groundAndCoverageResolution=.5,
            groundMaskRevision=atlas.meta['createdAt'],groundArea=atlas.meta['groundArea'],unknownArea=atlas.meta['unknownArea'],targetArea=atlas.meta['targetArea']),
        evidence=['mission.json','after-camera.png','after-depth.npz','after-calibration.json','airborne-calibration.json','setup.json','prepared.json'],
        limitations=['Setup position resets are excluded from mission telemetry and coverage.',
            'Original 0.1m image sampling is not a claim of 0.1m world-coordinate accuracy.',
            'Ground validation covers visible ground candidates in the local test corridor; whole-district semantic ground truth is not certified.',
            'Unverified building/tree columns are blocked for flight regardless of rendered DSM height.'])
    atomic_json(OUT/'acceptance.json',report);print(json.dumps(report['summary'],ensure_ascii=False),flush=True)
    print('ACCEPTANCE',report['status'],criteria,flush=True);return report


def run(budget=180,max_altitude=60):
    """Reproducible setup -> continuous real flight -> independent check -> landing."""
    from urllib.request import build_opener,ProxyHandler,Request
    from urllib.error import HTTPError
    opener=build_opener(ProxyHandler({}));base='http://127.0.0.1:8770/api/coverage/'
    def post(path,data):
        try:return json.load(opener.open(Request(base+path,data=json.dumps(data).encode(),headers={'Content-Type':'application/json'}),timeout=150))
        except HTTPError as exc:raise RuntimeError(exc.read().decode()) from exc
    state=json.load(opener.open(base+'state',timeout=10))
    if state.get('workerActive'):raise RuntimeError('Another coverage mission is running')
    post('configure',dict(source='District01',strategy='dynamic',budget=budget,resolution=.5,maxAltitude=max_altitude))
    OUT.mkdir(parents=True,exist_ok=True)
    (OUT/'ground-mask-during-flight.json').write_bytes((ROOT/'data/coverage-district01/manifest.json').read_bytes())
    prepare();post('live',dict(camera='0',vehicle='',port=41451,control=True))
    while True:
        state=json.load(opener.open(base+'state',timeout=10))
        print(state['status'],state['metrics']['elapsed'],state['metrics']['coveredArea'],flush=True)
        if not state.get('workerActive'):break
        time.sleep(3)
    report=None
    try:report=finalize()
    finally:
        landing=post('land',{}).get('landing')
        atomic_json(OUT/'landing.json',landing)
        if report:
            report['landing']=landing;report['evidence'].extend(['landing.json','ground-mask-during-flight.json'])
            atomic_json(OUT/'acceptance.json',report)
    return report

if __name__=='__main__':
    p=argparse.ArgumentParser();p.add_argument('action',choices=['prepare','capture','finalize','run']);p.add_argument('--label',default='before')
    p.add_argument('--budget',type=float,default=180);p.add_argument('--max-altitude',type=float,default=60);a=p.parse_args()
    if a.action=='prepare':prepare()
    elif a.action=='finalize':finalize()
    elif a.action=='run':run(a.budget,a.max_altitude)
    else:capture(a.label)

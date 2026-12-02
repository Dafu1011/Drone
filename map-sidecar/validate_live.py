import json,time,urllib.request,airsim
from pathlib import Path
c=airsim.MultirotorClient(timeout_value=15)
def map_state():
    with urllib.request.urlopen('http://127.0.0.1:8765/api/state',timeout=5) as r:return json.load(r)
before=map_state();s=c.getMultirotorState();z=s.kinematics_estimated.position.z_val
c.moveByVelocityZAsync(0,1,z,3,yaw_mode=airsim.YawMode(False,270)).join()
c.hoverAsync().join()
time.sleep(1)
after=map_state();p=c.getMultirotorState().kinematics_estimated.position;t=after['telemetry']
error=((t['x']-p.y_val)**2+(t['y']-p.x_val)**2)**.5
evidence={'before':before['telemetry'],'after':t,'actualNED':[p.x_val,p.y_val,p.z_val],'mapPositionErrorMeters':error,'cellCount':after['cellCount'],'recordSession':after['session'],'trailLength':len(after['trail'])}
Path(__file__).with_name('data').joinpath('live-validation.json').write_text(json.dumps(evidence,indent=2),encoding='utf8')
print(json.dumps(evidence,indent=2),flush=True)
assert error<1,'Telemetry position mismatch'
assert abs(t['x']-before['telemetry']['x'])>.1,'No observed eastward motion'

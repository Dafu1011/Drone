import airsim,json,time
from pathlib import Path
c=airsim.MultirotorClient(timeout_value=20)
start=c.getMultirotorState().kinematics_estimated.position
positions=[]
for vx,vy,yaw in [(2,0,0),(0,2,90),(-2,0,180),(0,-2,270)]:
    c.moveByVelocityZAsync(vx,vy,-100,4,yaw_mode=airsim.YawMode(False,yaw)).join()
    s=c.getMultirotorState();p=s.kinematics_estimated.position
    positions.append({'ned':[p.x_val,p.y_val,p.z_val],'simTimestamp':int(s.timestamp)//1000000})
    print('WAYPOINT',positions[-1],flush=True)
c.hoverAsync().join()
Path(__file__).with_name('data').joinpath('flight-validation.json').write_text(json.dumps({'description':'Short simulated velocity task; not a full search mission','start':[start.x_val,start.y_val,start.z_val],'waypoints':positions},indent=2),encoding='utf8')

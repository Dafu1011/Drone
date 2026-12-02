"""Isolated simulator control diagnosis; all repositioning is setup, never coverage."""
import json
import time
from pathlib import Path
import fast_rpc
import airsim


def main():
    c=airsim.MultirotorClient(timeout_value=20);a=airsim;records=[]
    try:
        c.simPause(True);c.enableApiControl(True);c.armDisarm(True)
        for yaw,vn,ve in [(0,1.5,0),(303,1.5,0),(303,0,0),(303,-1,-1)]:
            c.simPause(True)
            k=a.KinematicsState();k.position=a.Vector3r(6370,-4185,-35);k.orientation=a.to_quaternion(0,0,yaw*3.141592653589793/180)
            k.linear_velocity=a.Vector3r();k.angular_velocity=a.Vector3r();k.linear_acceleration=a.Vector3r();k.angular_acceleration=a.Vector3r()
            c.simSetKinematics(k,True)
            c.simPause(False)
            s0=c.getMultirotorState();p0=s0.kinematics_estimated.position;start=time.monotonic()
            c.moveByVelocityZAsync(vn,ve,-35,3,drivetrain=a.DrivetrainType.MaxDegreeOfFreedom,yaw_mode=a.YawMode(False,yaw)).join()
            s=c.getMultirotorState();p=s.kinematics_estimated.position;v=s.kinematics_estimated.linear_velocity
            row=dict(yaw=yaw,commandNED=[vn,ve,-35],startNED=[p0.x_val,p0.y_val,p0.z_val],endNED=[p.x_val,p.y_val,p.z_val],velocityNED=[v.x_val,v.y_val,v.z_val],wallSeconds=time.monotonic()-start)
            records.append(row);print(row,flush=True)
        Path('coverage_runs/district01-live/control-probe.json').write_text(json.dumps(dict(setupOnly=True,records=records),indent=2))
    finally:c.simPause(True)


def intervals():
    import numpy as np
    c=airsim.MultirotorClient(timeout_value=20);a=airsim;records=[]
    try:
        for mode in ['long','joined','overlap','velocity']:
            c.simPause(True);c.reset();c.simPause(True);c.enableApiControl(True);c.armDisarm(True)
            k=a.KinematicsState();k.position=a.Vector3r(6370,-4185,-35);k.orientation=a.to_quaternion(0,0,0)
            k.linear_velocity=a.Vector3r();k.angular_velocity=a.Vector3r();k.linear_acceleration=a.Vector3r();k.angular_acceleration=a.Vector3r()
            c.simSetKinematics(k,True);c.simPause(False);start=time.monotonic();trace=[]
            if mode=='long':c.moveByVelocityZAsync(-2,0,-35,8,yaw_mode=a.YawMode(False,0)).join()
            else:
                while time.monotonic()-start<8:
                    s=c.getMultirotorState();p=s.kinematics_estimated.position
                    if mode=='velocity':c.moveByVelocityAsync(-2,0,float(np.clip((-35-p.z_val)*1.2,-3,3)),.3,yaw_mode=a.YawMode(False,0)).join()
                    elif mode=='joined':c.moveByVelocityZAsync(-2,0,-35,.3,yaw_mode=a.YawMode(False,0)).join()
                    else:c.moveByVelocityZAsync(-2,0,-35,1,yaw_mode=a.YawMode(False,0));time.sleep(.1)
                    trace.append([p.x_val,p.y_val,p.z_val])
            s=c.getMultirotorState();p=s.kinematics_estimated.position
            row=dict(mode=mode,endNED=[p.x_val,p.y_val,p.z_val],trace=trace);records.append(row);print(mode,row['endNED'],flush=True)
        Path('coverage_runs/district01-live/control-interval-probe.json').write_text(json.dumps(dict(setupOnly=True,records=records)))
    finally:c.simPause(True)


if __name__=='__main__':
    import sys
    intervals() if '--intervals' in sys.argv else main()

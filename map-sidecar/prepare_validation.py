import airsim,time
for i in range(90):
    try:
        c=airsim.MultirotorClient(timeout_value=3)
        if c.ping():break
    except Exception:time.sleep(2)
else:raise RuntimeError('Simulator unavailable')
c.simPause(True)
c.simSetVehiclePose(airsim.Pose(airsim.Vector3r(7481.666,-3555.187,-100),airsim.to_quaternion(0,0,0)),True)
print('TEST POSITION SET / SIMULATION PAUSED',flush=True)

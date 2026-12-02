import airsim,time,json,math
from pathlib import Path
c=airsim.VehicleClient(timeout_value=10)
names=list(dict.fromkeys(c.simListSceneObjects()))
start=time.monotonic();positions=[]
for n in names[::max(1,len(names)//100)]:
    p=c.simGetObjectPose(n).position
    if all(math.isfinite(v) for v in [p.x_val,p.y_val,p.z_val]):positions.append([n,p.x_val,p.y_val,p.z_val])
print('seconds',time.monotonic()-start,'positions',len(positions))
print('ranges',[[min(p[i] for p in positions),max(p[i] for p in positions)] for i in [1,2,3]])
Path('map-sidecar/data/anchor-sample.json').write_text(json.dumps(positions),encoding='utf8')
print(positions[:10])

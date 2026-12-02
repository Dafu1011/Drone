import airsim,json,time
from pathlib import Path
out=Path(__file__).parent/'data';out.mkdir(exist_ok=True)
c=airsim.MultirotorClient(timeout_value=15)
report={}
for name,fn in [('ping',c.ping),('vehicles',c.listVehicles),('state',c.getMultirotorState),('camera',lambda:c.simGetCameraInfo('0')),('objects',c.simListSceneObjects)]:
    try:
        v=fn()
        if name=='objects':
            (out/'object_names.json').write_text(json.dumps(v,ensure_ascii=False),encoding='utf8')
            v={'count':len(v),'sample':v[:30]}
        elif hasattr(v,'to_msgpack'):v=v.to_msgpack()
        report[name]=v
        print(name,str(v)[:1600],flush=True)
    except Exception as e:
        report[name]={'error':str(e)};print(name,'ERROR',e,flush=True)
(out/'probe.json').write_text(json.dumps(report,default=lambda x:x.to_msgpack() if hasattr(x,'to_msgpack') else str(x),indent=2),encoding='utf8')

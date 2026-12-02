"""Read-only scene inventory. Object pivots define a survey envelope, not building geometry."""
import argparse,json,time,math
from pathlib import Path
import fast_rpc
import airsim
from scene_identity import capture_scene_reference

def inventory(port=41451):
    c=airsim.VehicleClient(port=port,timeout_value=30)
    raw_names=c.simListSceneObjects()
    names=list(dict.fromkeys(raw_names));out=[]
    for i,n in enumerate(names):
        p=c.simGetObjectPose(n).position
        if all(math.isfinite(v) for v in [p.x_val,p.y_val,p.z_val]):out.append({'name':n,'east':p.y_val,'north':p.x_val,'up':-p.z_val})
        if i%5000==0:print('Inventory',i,'/',len(names),flush=True)
    if not out:raise RuntimeError('Scene inventory empty')
    identity=capture_scene_reference(c,raw_names)
    result={'objectCount':len(names),'validCount':len(out),'sceneFingerprint':identity['fingerprint'],
            'sceneIdentity':identity,'rawObjectNames':raw_names,'objects':out,
            'note':'Object pivots, not building bounds or roof heights; duplicate names are excluded from identity.'}
    path=Path(__file__).parent/'data'/'scene-inventory.json';tmp=path.with_suffix('.tmp');tmp.write_text(json.dumps(result,ensure_ascii=False),encoding='utf8');tmp.replace(path)
    return result
if __name__=='__main__':
    p=argparse.ArgumentParser();p.add_argument('--port',type=int,default=41451);inventory(p.parse_args().port)

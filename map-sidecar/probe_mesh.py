import json,time,airsim
from pathlib import Path
p=Path(__file__).parent/'data'
c=airsim.VehicleClient(timeout_value=45)
print('mesh request',flush=True)
try:
    meshes=c.simGetMeshPositionVertexBuffers()
    result={'count':len(meshes),'samples':[{'name':m.name,'vertices':len(m.vertices),'position':str(m.position)} for m in meshes[:10]]}
    print(result,flush=True)
    (p/'mesh_probe.json').write_text(json.dumps(result,indent=2),encoding='utf8')
except Exception as e:
    print(type(e).__name__,str(e),flush=True)
    (p/'mesh_probe.json').write_text(json.dumps({'error':str(e)}),encoding='utf8')

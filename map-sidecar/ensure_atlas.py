"""Reuse a matching atlas; otherwise survey the packaged world in an isolated instance."""
import argparse,json,socket,subprocess,sys,time,os
from pathlib import Path
import fast_rpc
import airsim
from scene_identity import scene_identity
from build_atlas import atomic
from pack_atlas import pack
ROOT=Path(__file__).parent;DATA=ROOT/'data'
def listening(port):
    try:
        with socket.create_connection(('127.0.0.1',port),timeout=.5):return True
    except OSError:return False

def main():
    a=argparse.ArgumentParser();a.add_argument('--port',type=int,default=41451);a.add_argument('--district01',action='store_true');a.add_argument('--district02',action='store_true');args=a.parse_args()
    guard=socket.socket()
    try:guard.bind(('127.0.0.1',8768));guard.listen(1)
    except OSError:return
    if listening(8767):print('Survey already running',flush=True);return
    fingerprint=None
    for _ in range(180):
        try:
            c=airsim.VehicleClient(port=args.port,timeout_value=5)
            if c.ping():fingerprint=scene_identity(c);break
        except Exception:time.sleep(2)
    if fingerprint is None:raise RuntimeError('Task simulator unavailable; saved map remains available')
    north=args.district02 or (not args.district01 and (DATA/'atlases'/('atlas-'+fingerprint[:12]+'-v9')/'manifest.json').exists())
    district=args.district01 or (DATA/'atlases'/('atlas-'+fingerprint[:12]+'-v8')/'manifest.json').exists()
    version='atlas-'+fingerprint[:12]+('-v9' if north else '-v8' if district else '-v7');saved=DATA/'atlases'/version/'manifest.json'
    if saved.exists():
        m=json.loads(saved.read_text(encoding='utf8'))
        if m.get('fingerprint')==fingerprint and m.get('status')=='surveyed':
            atomic(DATA/'atlas-current.json',m)
            if not (saved.parent/'atlas.zip').exists():pack(version)
            atomic(DATA/'atlas-job.json',{'status':'cached','version':version,'done':len(m['tiles']),'total':len(m['tiles'])})
            print('Reused',version,flush=True);return
    atomic(DATA/'atlas-job.json',{'status':'inventory','updatedAt':int(time.time()*1000)})
    inv=DATA/'scene-inventory.json'
    if not inv.exists() or json.loads(inv.read_text(encoding='utf8')).get('sceneFingerprint')!=fingerprint:
        from inventory_scene import inventory
        # A fresh inventory captures and persists the new fixed reference.
        fingerprint=inventory(args.port)['sceneFingerprint']
    owned=False
    if not listening(41454):
        exe=ROOT.parent/'EmbodiedCity'/'Windows'/'TrafficSimulation.exe'
        settings=ROOT/'survey-settings.json'
        # PowerShell explicitly hides the survey launcher; it never touches task processes.
        launch=ROOT/'Start-Survey.ps1'
        subprocess.run(['powershell.exe','-NoProfile','-ExecutionPolicy','Bypass','-File',str(launch)],check=True)
        owned=True
    try:
        subprocess.run([sys.executable,'-u',str(ROOT/'build_scene_atlas.py'),'--expected-fingerprint',fingerprint]+(['--district02'] if north else ['--district01'] if district else []),check=True,cwd=ROOT)
    finally:
        if owned:subprocess.run(['powershell.exe','-NoProfile','-ExecutionPolicy','Bypass','-File',str(ROOT/'Stop-Survey.ps1')],check=False)
if __name__=='__main__':
    try:main()
    except Exception as exc:
        atomic(DATA/'atlas-job.json',{'status':'failed','error':str(exc),'updatedAt':int(time.time()*1000)});raise

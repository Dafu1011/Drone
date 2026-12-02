"""Atomic, local CLI-to-console snapshots. The viewer never owns the aircraft."""
import json
from pathlib import Path
import re
import time
import threading


def atomic(path,value,binary=False):
    path=Path(path);path.parent.mkdir(parents=True,exist_ok=True);tmp=path.with_suffix(path.suffix+'.tmp')
    if binary:tmp.write_bytes(value)
    else:tmp.write_text(json.dumps(value,ensure_ascii=False,allow_nan=False),encoding='utf-8')
    for attempt in range(4):
        try:tmp.replace(path);return
        except PermissionError:
            if attempt==3:raise
            time.sleep(.02)


class LivePublisher:
    def __init__(self,root,mission):
        self.root=Path(root)/'coverage_runs/cli-live';self.mission=mission
        self.folder=self.root/mission.id;self.folder.mkdir(parents=True,exist_ok=True)
        surface=getattr(mission,'surface_coverage',None)
        atomic(self.folder/'world.json',(surface.world if surface else mission.world).public())
        self.last_write=0.;self.warning=''
        self._publish_lock=threading.RLock()

    def publish(self,phase='search',force=False):
        with self._publish_lock:return self._publish(phase,force)

    def _publish(self,phase='search',force=False):
        if not force and time.monotonic()-self.last_write<2:return
        try:
            data=self.mission.public();data.update(external=True,externalPhase=phase,updatedAt=time.time())
            atomic(self.folder/'state.json',data)
            if self.mission.adapter and self.mission.adapter.latest_rgb:
                atomic(self.folder/'camera.png',self.mission.adapter.latest_rgb,True)
            atomic(self.root/'latest.json',dict(id=self.mission.id,phase=phase,updatedAt=data['updatedAt']))
            self.last_write=time.monotonic()
        except (OSError,ValueError) as exc:
            # Display/recording failures must not abandon the flight controller.
            if not self.warning:print('Console snapshot failed:',exc,flush=True)
            self.warning=str(exc)

    def finish(self,landing=None):
        if landing is not None:self.mission.final_landing=landing
        data=self.mission.public(True)
        if landing is not None:data['landing']=landing
        atomic(self.folder/'replay.json',data)
        self.publish('finished',True)


class LiveReader:
    def __init__(self,root):self.root=Path(root)/'coverage_runs/cli-live';self.cached=None;self.signature=None

    def folder(self):
        index=self.root/'latest.json'
        if not index.exists():return None
        data=json.loads(index.read_text(encoding='utf-8'));identifier=data.get('id','')
        if not re.fullmatch(r'[A-Za-z0-9_-]{1,100}',identifier):raise ValueError('Invalid CLI task ID')
        return self.root/identifier

    def state(self,world=False):
        folder=self.folder()
        if folder is None:return None
        file=folder/'state.json';signature=(str(folder),file.stat().st_mtime_ns)
        if signature!=self.signature:
            self.cached=json.loads(file.read_text(encoding='utf-8'));self.signature=signature
        data=dict(self.cached);phase=data.get('externalPhase','finished')
        data['externalStale']=phase!='finished' and time.time()-data['updatedAt']>45
        # An unresolved landing failure must not unlock another controller just
        # because its heartbeat disappeared; aircraft release is not confirmed.
        data['workerActive']=phase!='finished' and (not data['externalStale'] or phase in ('landing','landing_failed'))
        if world:data['world']=json.loads((folder/'world.json').read_text(encoding='utf-8'))
        return data

    def replay(self):
        folder=self.folder()
        if folder is None:raise ValueError('No CLI task is recorded')
        return (folder/'replay.json').read_bytes()

    def camera(self):
        folder=self.folder()
        if folder is None or not (folder/'camera.png').exists():return None
        return (folder/'camera.png').read_bytes()


def import_completed(root,path):
    """Expose an existing CLI run without changing its observations or outcome."""
    path=Path(path);data=json.loads(path.read_text(encoding='utf-8'))
    if data.get('schema')!=1 or not data.get('search') or data.get('status') not in ('complete','stopped','error'):
        raise ValueError('Expected a completed search recording')
    identifier=data['id']
    if not re.fullmatch(r'[A-Za-z0-9_-]{1,100}',identifier):raise ValueError('Invalid task ID')
    base=Path(root)/'coverage_runs/cli-live';folder=base/identifier
    atomic(folder/'world.json',data['world']);atomic(folder/'replay.json',data)
    compact={k:v for k,v in data.items() if k not in ('world','events','controlTelemetry','firstSeen','lastSeen','sampleCounts')}
    compact.update(external=True,externalPhase='finished',updatedAt=time.time())
    atomic(folder/'state.json',compact)
    for item in reversed(data['search'].get('detections',[])):
        if not item.get('image'):continue
        image=(path.parent/item['image']).resolve()
        if path.parent.resolve() in image.parents and image.is_file():
            atomic(folder/'camera.png',image.read_bytes(),True);break
    atomic(base/'latest.json',dict(id=identifier,phase='finished',updatedAt=compact['updatedAt']))

"""Export a recorded task to browser replay JSON, without a running simulator."""
import argparse,json
from pathlib import Path

def main():
    p=argparse.ArgumentParser();p.add_argument('session',type=Path);p.add_argument('--output',type=Path,required=True);a=p.parse_args()
    manifest=json.loads((a.session/'manifest.json').read_text(encoding='utf8'))
    trail=[];last=None
    with (a.session/'telemetry.jsonl').open(encoding='utf8') as f:
        for line in f:
            d=json.loads(line);trail.append([d['x'],d['y'],d['z'],d['timestamp'],d['yaw']]);last=d
    cells={};obs=a.session/'observations.jsonl'
    if obs.exists():
        import math
        with obs.open(encoding='utf8') as f:
            for line in f:
                d=json.loads(line)
                for x,y,z,r,g,b in d['points']:
                    ix,iy=math.floor(x/2),math.floor(y/2);key=(ix,iy)
                    c=cells.setdefault(key,dict(ix=ix,iy=iy,x=ix*2,y=iy*2,z=z,minimum=z,color=[r,g,b],count=0))
                    if z>=c['z']-.3:c['color']=[r,g,b];c['z']=max(c['z'],z)
                    c['minimum']=min(c['minimum'],z);c['count']+=1;c['lastSeen']=d['timestamp'];c['lastSession']=manifest['session']
    result=dict(scene=manifest.get('scene'),session=manifest['session'],trail=trail,telemetry=last,cells=list(cells.values()),resolution=2,note='Trajectory replay with final sampled surface snapshot, not historical coverage reconstruction')
    a.output.write_text(json.dumps(result,ensure_ascii=False),encoding='utf8')
    print('Exported',len(trail),'positions and',len(cells),'surface cells to',a.output)
if __name__=='__main__':main()

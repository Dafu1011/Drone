from pathlib import Path
p=Path('map-sidecar/build_atlas.py');s=p.read_text(encoding='utf8');s=s.replace("    for x,y in sorted(centers):tiles.append", "    if not centers:raise RuntimeError('No main city anchors')\n    minx,maxx=min(x for x,y in centers),max(x for x,y in centers);miny,maxy=min(y for x,y in centers),max(y for x,y in centers)\n    if ((maxx-minx)//1000+1)*((maxy-miny)//1000+1)>400:raise RuntimeError('Main city survey envelope exceeds 400 tiles; review scene extent')\n    centers={(x,y) for x in range(minx,maxx+1,1000) for y in range(miny,maxy+1,1000)}\n    for x,y in sorted(centers):tiles.append").replace("+'-v2'","+'-v3'");p.write_text(s,encoding='utf8')
p=Path('map-sidecar/ensure_atlas.py');s=p.read_text(encoding='utf8').replace("+'-v2'","+'-v3'");p.write_text(s,encoding='utf8')
import json,shutil
root=Path('map-sidecar/data/atlases');old=root/'atlas-7ddafcd9dbd1-v2';new=root/'atlas-7ddafcd9dbd1-v3';new.mkdir(exist_ok=True);m=json.loads((old/'manifest.json').read_text(encoding='utf8'));m['version']=new.name;m['status']='building'
for t in m['tiles']:
    for suffix in ['rgb.png','height.png','difficulty.png','dsm.npz','dsm.f32']:shutil.copy2(old/(t['id']+'-'+suffix),new/(t['id']+'-'+suffix))
(new/'manifest.json').write_text(json.dumps(m,ensure_ascii=False),encoding='utf8')

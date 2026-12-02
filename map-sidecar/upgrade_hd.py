from pathlib import Path
import json,shutil
p=Path('map-sidecar/build_atlas.py');s=p.read_text(encoding='utf8');s=s.replace("    # Detailed city first", "    # HD survey: independent closer captures, 1 m cells, overlapping 800 m blocks.\n    bx,by,bX,bY=minx-100,miny-100,maxx+1100,maxy+1100\n    for x in range(bx,bX,800):\n        for y in range(by,bY,800):\n            tiles.append(dict(id=f'hd-{x}-{y}',bounds=[max(bx,x-100),max(by,y-100),min(bX,x+900),min(bY,y+900)],resolution=1,altitude=1000,level=2))\n    # Detailed city first")
s=s.replace("+'-v3'","+'-v4'");s=s.replace("size=5);minimum=minimum_filter(np.nan_to_num(dsm,nan=1e6),size=5)","size=max(3,round(20/resolution)|1));minimum=minimum_filter(np.nan_to_num(dsm,nan=1e6),size=max(3,round(20/resolution)|1))");p.write_text(s,encoding='utf8')
p=Path('map-sidecar/ensure_atlas.py');s=p.read_text(encoding='utf8').replace("+'-v3'","+'-v4'");p.write_text(s,encoding='utf8')
p=Path('map-sidecar/survey-settings.json');d=json.loads(p.read_text(encoding='utf-8-sig'))
for c in d['CameraDefaults']['CaptureSettings']:c['Width']=2048;c['Height']=2048
p.write_text(json.dumps(d),encoding='utf8')
root=Path('map-sidecar/data/atlases');old=root/'atlas-7ddafcd9dbd1-v3';new=root/'atlas-7ddafcd9dbd1-v4';new.mkdir(exist_ok=True);m=json.loads((old/'manifest.json').read_text(encoding='utf8'));m.update(version=new.name,status='building');m.pop('completedAt',None)
for t in m['tiles']:
 for suffix in ['rgb.png','height.png','difficulty.png','dsm.npz','dsm.f32']:shutil.copy2(old/(t['id']+'-'+suffix),new/(t['id']+'-'+suffix))
(new/'manifest.json').write_text(json.dumps(m,ensure_ascii=False),encoding='utf8')
p=Path('map-sidecar/atlas_previews.py');s=p.read_text(encoding='utf-8-sig').replace("r=32 if scope=='full' else 4","r=32 if scope=='full' else min(t['resolution'] for t in chosen)");p.write_text(s,encoding='utf8')
p=Path('map-sidecar/public/atlas-view.mjs');s=p.read_text(encoding='utf8').replace("id==='coverage'?.45:id==='semantic'?.8:1","id==='coverage'?.72:1").replace('ctx.imageSmoothingEnabled=true;','ctx.imageSmoothingEnabled=layer===\'rgb\'&&(q[0]-p[0])<=img.naturalWidth;ctx.imageSmoothingQuality=\'high\';');p.write_text(s,encoding='utf8')

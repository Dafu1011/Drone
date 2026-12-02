from pathlib import Path
import json,shutil
p=Path('map-sidecar/build_atlas.py');s=p.read_text(encoding='utf8');s=s.replace('    # Detailed city first',"    for tile in list(tiles):\n        if tile['level']==2:tiles.append({**tile,'id':tile['id'].replace('hd-','uhd-',1),'resolution':0.5,'level':3})\n    # Detailed city first").replace("+'-v4'","+'-v5'").replace('    # Require explicit ComputerVision',"    c=airsim.VehicleClient(port=args.port,timeout_value=90)\n    # Require explicit ComputerVision")
s=s.replace("tile.update(status='captured',validFraction=valid,", "tile.update(status='captured',captureWidth=dep.width,captureHeight=dep.height,validFraction=valid,");p.write_text(s,encoding='utf8')
p=Path('map-sidecar/fast_rpc.py');s=p.read_text(encoding='utf8').replace("kwargs.setdefault('strict_map_key',False)","kwargs.setdefault('strict_map_key',False)\n        kwargs.setdefault('max_buffer_size',512*1024*1024)");p.write_text(s,encoding='utf8')
p=Path('map-sidecar/ensure_atlas.py');s=p.read_text(encoding='utf8').replace("+'-v4'","+'-v5'");p.write_text(s,encoding='utf8')
p=Path('map-sidecar/survey-settings.json');d=json.loads(p.read_text(encoding='utf8'))
for c in d['CameraDefaults']['CaptureSettings']:c['Width']=4096;c['Height']=4096
p.write_text(json.dumps(d),encoding='utf8')
p=Path('map-sidecar/public/atlas-view.mjs');s=p.read_text(encoding='utf8').replace("if(tile.level===2&&", "if(tile.level>=3&&scale*(devicePixelRatio||1)<.35)continue;if(tile.level===2&&");p.write_text(s,encoding='utf8')
root=Path('map-sidecar/data/atlases');old=root/'atlas-7ddafcd9dbd1-v4';new=root/'atlas-7ddafcd9dbd1-v5';new.mkdir(exist_ok=True);m=json.loads((old/'manifest.json').read_text(encoding='utf8'));m.update(version=new.name,status='building');m.pop('completedAt',None)
for t in m['tiles']:
 for suffix in ['rgb.png','height.png','difficulty.png','dsm.npz','dsm.f32']:shutil.copy2(old/(t['id']+'-'+suffix),new/(t['id']+'-'+suffix))
(new/'manifest.json').write_text(json.dumps(m,ensure_ascii=False),encoding='utf8')

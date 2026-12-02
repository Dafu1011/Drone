from pathlib import Path
root=Path(__file__).resolve().parents[1]
p=root/'public/atlas-view.mjs';s=p.read_text(encoding='utf8')
s=s.replace('let finest=Infinity;', "const displayPixels=visible.filter(t=>t.kind==='display-detail').reduce((n,t)=>n+(t.bounds[2]-t.bounds[0])*(t.bounds[3]-t.bounds[1])/(t.resolution*t.resolution),0);let finest=Infinity;")
s=s.replace("tile.kind==='display-detail'&&scale*(devicePixelRatio||1)<.5", "tile.kind==='display-detail'&&(scale*(devicePixelRatio||1)<.5||displayPixels>32000000)")
p.write_text(s,encoding='utf8')
p=root/'build_scene_atlas.py';s=p.read_text(encoding='utf8').replace("t.get('kind')!='district-overview'", "t.get('kind') not in ['district-overview','display-detail']")
p.write_text(s,encoding='utf8')

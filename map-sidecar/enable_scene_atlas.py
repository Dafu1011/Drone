from pathlib import Path
p=Path('map-sidecar/ensure_atlas.py');s=p.read_text(encoding='utf8').replace("+'-v5'","+'-v7'").replace("ROOT/'build_atlas.py'","ROOT/'build_scene_atlas.py'");p.write_text(s,encoding='utf8')

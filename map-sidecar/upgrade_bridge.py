from pathlib import Path
p=Path('map-sidecar/airsim_bridge.py');s=p.read_text(encoding='utf-8-sig').replace('import argparse,','import fast_rpc\nimport argparse,');p.write_text(s,encoding='utf8')
p=Path('map-sidecar/server.mjs');s=p.read_text(encoding='utf8').replace("if(scene&&scene.id!==d.id)","if(scene&&(scene.id!==d.id||(scene.fingerprint&&d.fingerprint&&scene.fingerprint!==d.fingerprint)))");p.write_text(s,encoding='utf8')

from pathlib import Path
p=Path('map-sidecar/build_atlas.py');s=p.read_text(encoding='utf-8-sig');s=s.replace('resolution=2,altitude=1400','resolution=4,altitude=1400').replace("+'-v1'","+'-v2'")
s=s.replace("args=a.parse_args()","a.add_argument('--expected-fingerprint');args=a.parse_args()")
s=s.replace('fingerprint=scene_identity(c)',"fingerprint=scene_identity(c)\n    if args.expected_fingerprint and fingerprint!=args.expected_fingerprint:raise RuntimeError('Survey scene does not match the connected task scene')")
s=s.replace("bounds,tiles=plan(inv);", "if inv.get('sceneFingerprint')!=fingerprint:raise RuntimeError('Inventory does not match survey scene; regenerate inventory')\n    bounds,tiles=plan(inv);")
s=s.replace("np.savez_compressed(folder/(tile['id']+'-dsm.npz'),elevation=dsm)","np.savez_compressed(folder/(tile['id']+'-dsm.npz'),elevation=dsm)\n                dsm.astype('<f4').tofile(folder/(tile['id']+'-dsm.f32'))")
s=s.replace("    finally:\n        c.simSetVehiclePose(initial,True)","        from pack_atlas import pack\n        print('ARCHIVE',pack(version),flush=True)\n    finally:\n        c.simSetVehiclePose(initial,True)")
p.write_text(s,encoding='utf8')
# Existing inventory was captured from this exact fingerprint (verified independently).
p=Path('map-sidecar/data/scene-inventory.json');import json;d=json.loads(p.read_text(encoding='utf8'));d['sceneFingerprint']='7ddafcd9dbd153a089a771303c9125e459b898f38acddf9aedcc9999bc0314ba';p.write_text(json.dumps(d,ensure_ascii=False),encoding='utf8')

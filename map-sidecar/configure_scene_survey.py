from pathlib import Path
import json,math
p=Path('map-sidecar/survey-settings.json');d=json.loads(p.read_text(encoding='utf8'))
for c in d['CameraDefaults']['CaptureSettings']:c.update(Width=4096,Height=4096,FOV_Degrees=math.degrees(2*math.atan(200/1500)))
p.write_text(json.dumps(d),encoding='utf8')

"""Read one actual AirSim RGB/depth frame and call local vision; sends no flight command."""
import json
from pathlib import Path
import time
from PIL import Image
import io
from .district import DistrictAtlas
from .search_targets import scene_world,load_task,LocalVisualDetector
from .airsim_adapter import AirSimAdapter


def main():
    root=Path(__file__).resolve().parents[1];out=root/'coverage_runs/search-smoke';out.mkdir(parents=True,exist_ok=True)
    world=scene_world(DistrictAtlas(root),'Scene1');task=load_task(root,'1','Scene1');detector=LocalVisualDetector(task)
    adapter=AirSimAdapter(world,control=False)
    started=time.monotonic()
    try:
        pose,camera,R,depth,stamp=adapter.capture()
        with Image.open(io.BytesIO(adapter.latest_rgb)) as rgb:
            if rgb.size!=(camera.width,camera.height):raise ValueError('RGB/depth dimensions differ')
        frame=dict(pose=pose,camera=camera,R=R,depth=depth,stamp=stamp,rgb=adapter.latest_rgb,
                   rgb_shape=adapter.latest_rgb_shape,rgb_stamp=adapter.latest_rgb_stamp)
        result=detector.detect(frame,timeout=30)
        (out/'camera.png').write_bytes(frame['rgb'])
        report=dict(status='passed',kind='read-only integration smoke; NOT search or absence acceptance',
                    task=task,stamp=stamp,cameraPose=pose.public(),result=result,wallSeconds=round(time.monotonic()-started,3),
                    flightCommandsSent=False,negativeValidation=False)
    except Exception as exc:
        report=dict(status='failed',error=type(exc).__name__+': '+str(exc),flightCommandsSent=False)
    finally:adapter.close()
    (out/'integration.json').write_text(json.dumps(report,ensure_ascii=False,indent=2),encoding='utf-8')
    print(json.dumps(report,ensure_ascii=False),flush=True)
    if report['status']!='passed':raise SystemExit(1)


if __name__=='__main__':main()

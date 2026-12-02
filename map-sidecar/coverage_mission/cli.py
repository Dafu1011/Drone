"""Headless runner for CityAVOS task pipelines; no LLM/model weights required."""
import argparse
from pathlib import Path
import time
import json
from .world import demo_world,atlas_world
from .mission import Mission
from .planner import Config
from .district import DistrictAtlas
from .district_mission import DistrictMission

def main():
    p=argparse.ArgumentParser(description='Time-budgeted dynamic coverage mission')
    p.add_argument('--mode',choices=['synthetic','observe','fly'],default='synthetic')
    p.add_argument('--region',default='block');p.add_argument('--strategy',choices=['dynamic','lawnmower','rotate'],default='dynamic')
    p.add_argument('--budget',type=float,default=120);p.add_argument('--resolution',type=float,default=1)
    p.add_argument('--ground',type=float,default=0);p.add_argument('--max-altitude',type=float,default=60)
    p.add_argument('--camera',default='0');p.add_argument('--vehicle',default='');p.add_argument('--port',type=int,default=41451)
    p.add_argument('--output',default=None);a=p.parse_args();root=Path(__file__).resolve().parents[1]
    cfg=Config(budget=a.budget,max_altitude=a.max_altitude);cfg.validate();adapter=None;atlas=None
    if a.mode=='synthetic': world=demo_world(a.region,a.resolution)
    else:
        from .airsim_adapter import AirSimAdapter
        if a.region=='District01':atlas=DistrictAtlas(root);world=atlas.world()
        else:world=atlas_world(root,a.region,a.resolution,a.ground)
        adapter=AirSimAdapter(world,a.port,a.vehicle,a.camera,control=a.mode=='fly')
        if adapter.control:cfg.speed=2.;cfg.sample_seconds=2.;cfg.reserve=20.
    mission=DistrictMission(atlas,cfg,a.strategy,adapter.vehicle_pose(),adapter) if atlas else Mission(world,cfg,a.strategy,adapter.vehicle_pose() if adapter else None,adapter)
    try:
        while mission.status not in ('complete','stopped','error'):
            mission.tick()
            if mission.steps%10==0: print(json.dumps(mission.public()['metrics']),flush=True)
            if adapter:time.sleep(.1)
    except KeyboardInterrupt:mission.finish('stopped','user_stop')
    except Exception as exc:mission.finish('error',str(exc));raise
    finally:
        if adapter:adapter.close()
        print('Saved:',mission.save(a.output or root/'coverage_runs'),flush=True)
        if adapter and adapter.control:
            try:adapter.land()
            except Exception as exc:
                print('Landing failed; process remains alive to maintain hover:',exc,flush=True)
                while adapter.control_worker and adapter.control_worker.is_alive():
                    try:adapter.control_worker.join(timeout=1)
                    except KeyboardInterrupt:
                        try:adapter.land()
                        except Exception as retry:print('Hover retained:',retry,flush=True)

if __name__=='__main__':main()

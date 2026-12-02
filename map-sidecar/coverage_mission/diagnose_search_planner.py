"""Replan a saved search endpoint without connecting to the aircraft or target truth."""
import argparse
import json
from pathlib import Path
from types import SimpleNamespace as NS
import numpy as np
from scipy.ndimage import label
from .district import DistrictAtlas
from .world import World
from .m1.camera_fov import Camera,Pose
from .planner import Planner,Config
from .search_targets import scene_world,configure_navigation


def main():
    parser=argparse.ArgumentParser(description=__doc__);parser.add_argument('record',type=Path)
    parser.add_argument('--output',type=Path,required=True);args=parser.parse_args()
    root=Path(__file__).resolve().parents[1];data=json.loads(args.record.read_text(encoding='utf-8'))
    world=scene_world(DistrictAtlas(root),data['search']['task']['region']);first=data['trail'][0]
    home=Pose(*first[:3],first[4]);current=Pose(**data['events'][-1]['pose'])
    planner=Planner(world,Camera(),Config(**data['config']),home);configure_navigation(NS(world=world,planner=planner))
    planner.search_altitudes=[home.z,home.z-6];planner.explore_no_gain=True;planner.return_factor=2.
    planner.attempted={planner.view_key(Pose(**event['pose'])) for event in data['events']}
    planner.attempted.update(planner.view_key(Pose(**decision['target'])) for decision in data['decisions'])
    coverage=np.zeros(world.target.size,bool);coverage[data['search']['inspectedCells']]=True
    report=dict(record=data['id'],home=home.public(),current=current.public(),elapsed=data['search']['stoppedAt'],
                originalCoverage=data['metrics']['coverage'],originalSearchStop=data['search']['reason'],components={})
    for name,nav in [('old_ground_only',World(world.bounds,world.resolution,np.where(world.calibration_labels==1,world.surface,np.inf),world.ground,world.target)),('height_clearance',planner.navigation)]:
        surface=nav.sample(world.points[:,:2],planner.cfg.clearance+1).reshape(world.h,world.w)
        free=np.isfinite(surface)&(surface+planner.cfg.clearance<=home.z);components,_=label(free)
        x,y=world.index(home.position);component=components[y,x]
        ids=np.flatnonzero((components==component)&free) if component else []
        report['components'][name]=dict(freeCells=int(free.sum()),homeConnectedCells=len(ids),
            bounds=[float(world.points[ids,0].min()),float(world.points[ids,1].min()),float(world.points[ids,0].max()),float(world.points[ids,1].max())] if len(ids) else None)
    option=planner.choose(NS(seen=coverage),current,data['search']['stoppedAt'])
    report['diagnostics']=planner.last_diagnostics
    report['plannedView']=dict(pose=option['pose'].public(),path=option['path'],kind=option['kind'],gain=option['gain'],
        horizontalDisplacement=float(np.linalg.norm(option['pose'].position[:2]-current.position[:2])),
        returnPath=planner.path(option['pose'].position,home.position),seconds=option['duration']) if option else None
    report['groundMaskChanged']=False
    args.output.parent.mkdir(parents=True,exist_ok=True);args.output.write_text(json.dumps(report,indent=2),encoding='utf-8')
    print(json.dumps(report,indent=2))


if __name__=='__main__':main()

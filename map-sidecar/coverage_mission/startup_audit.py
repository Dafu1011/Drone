"""Audit every public dataset start; --live performs disarmed setup, never flight.

Run from map-sidecar: python -m coverage_mission.startup_audit [--live]
Tasks sharing the same Scene and six-value initial pose share a setup check.
Target coordinates are never used. Live mode requires an idle landed simulator
and leaves the vehicle disarmed with API control released at the last start.
"""
import argparse
import json
from pathlib import Path
import time
from types import SimpleNamespace

from .district import DistrictAtlas,atomic_json
from .flight_start import dataset_ground_start,takeoff_target
from .m1.camera_fov import Camera,Pose
from .planner import Config,Planner
from .search_targets import task_catalog,load_task,load_dataset_start,scene_world,configure_navigation


def run_audit(root,output,live=False,max_offset=15.,height=20.):
    root=Path(root);output=Path(output);atlas=DistrictAtlas(root)
    catalog=task_catalog(root)
    report=dict(schema=1,startedAt=time.strftime('%Y-%m-%dT%H:%M:%S'),
        mode='live-disarmed-setup' if live else 'offline',taskCount=catalog['taskCount'],
        atlasVersion=atlas.atlas['version'],fingerprint=atlas.atlas['fingerprint'],
        maxOffset=max_offset,takeoffHeight=height,flightCommanded=False,scenes=[],starts=[])
    if live:
        from .recover_control import controller_inventory,assert_no_controller
        assert_no_controller(controller_inventory(),root)
    for scene in catalog['scenes']:
        groups={}
        for task in scene['taskIds']:
            load_task(root,task,scene['id'])  # also validate every reference asset
            start=load_dataset_start(root,task,scene['id'])
            groups.setdefault(tuple(start['initialNED']),[]).append(task)
        world=scene_world(atlas,scene['id'])
        planner=Planner(world,Camera(),Config(),Pose(0,0,20))
        configure_navigation(SimpleNamespace(world=world,planner=planner))
        adapter=None
        if live:
            from .airsim_adapter import AirSimAdapter
            adapter=AirSimAdapter(world,control=False)
        summary=dict(region=scene['id'],tasks=scene['taskCount'],uniqueStarts=len(groups),passedTasks=0,passedStarts=0)
        for initial,ids in groups.items():
            row=dict(region=scene['id'],tasks=ids,initialNED=list(initial),status='checking')
            report['starts'].append(row)
            try:
                _,geometry=dataset_ground_start(planner,initial,height,max_offset)
                row['geometry']=geometry
                if live:
                    from .scene_start import prepare_dataset_start
                    assert_no_controller(controller_inventory(),root)
                    row['setup']=prepare_dataset_start(adapter,planner,load_dataset_start(root,ids[0],scene['id']),
                        height,max_offset=max_offset,audit_path=output.parent/('setup-'+scene['id']+'-'+ids[0]+'.json'))
                    actual=adapter.vehicle_pose()
                    target,ground=takeoff_target(planner,actual,height,row['setup']['groundContactCalibration'])
                    row['takeoffTargetENU']=target.position.tolist();row['contactGround']=ground
                    state=adapter.client.getMultirotorState(vehicle_name=adapter.vehicle)
                    row['finalState']=dict(landed=state.landed_state==adapter.airsim.LandedState.Landed,
                        apiControl=adapter.client.isApiControlEnabled(vehicle_name=adapter.vehicle),
                        rotorSpeeds=[float(r['speed']) for r in adapter.client.getRotorStates(vehicle_name=adapter.vehicle).rotors])
                    if (not row['finalState']['landed'] or row['finalState']['apiControl'] or
                        not row['finalState']['rotorSpeeds'] or any(abs(s)>=1 for s in row['finalState']['rotorSpeeds'])):
                        raise RuntimeError('Live setup did not leave a disarmed, landed, released vehicle')
                row['status']='passed';summary['passedTasks']+=len(ids);summary['passedStarts']+=1
            except Exception as exc:
                row.update(status='failed',error=str(exc))
            atomic_json(output,report)
            print('%s start task %s (%d tasks): %s%s'%(scene['id'],ids[0],len(ids),row['status'],
                ': '+row['error'] if 'error' in row else ''),flush=True)
            if live and row['status']=='failed':
                # Never keep teleporting after an unverified simulator setup.
                report['scenes'].append(summary);report['status']='failed';atomic_json(output,report)
                return report
        report['scenes'].append(summary);atomic_json(output,report)
    report['status']='passed' if all(r['status']=='passed' for r in report['starts']) else 'failed'
    report['finishedAt']=time.strftime('%Y-%m-%dT%H:%M:%S');atomic_json(output,report)
    return report


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--live',action='store_true');parser.add_argument('--start-offset',type=float,default=15.)
    parser.add_argument('--takeoff-height',type=float,default=20.)
    parser.add_argument('--output',type=Path)
    args=parser.parse_args();root=Path(__file__).resolve().parents[1]
    if not 0<=args.start_offset<=25:parser.error('--start-offset must be 0..25 metres')
    output=args.output or root/'coverage_runs/startup-audit'/('live.json' if args.live else 'offline.json')
    output.parent.mkdir(parents=True,exist_ok=True)
    report=run_audit(root,output,args.live,args.start_offset,args.takeoff_height)
    print(json.dumps(dict(status=report['status'],taskCount=report['taskCount'],scenes=report['scenes'],report=str(output)),ensure_ascii=False),flush=True)
    if report['status']!='passed':raise SystemExit(1)


if __name__=='__main__':main()

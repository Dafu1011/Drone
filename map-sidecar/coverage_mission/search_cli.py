"""Time-budgeted target search; this entry never imports legacy GT-based success logic."""
import argparse
import json
from pathlib import Path
from types import SimpleNamespace
import time
import uuid
from .district import DistrictAtlas
from .world import demo_world
from .planner import Config,Planner
from .m1.camera_fov import Camera,Pose
from .search import SearchMission,SearchPolicy
from .search_targets import load_task,load_dataset_start,task_catalog,scene_world,configure_navigation,LocalVisualDetector,IdealSyntheticDetector
from .live_feed import LivePublisher
from .result_report import build_result,format_result,save_result,report_record


def record_landing_failure(mission,publisher,folder,*,region,task,budget,error,landing_error,recording_errors,record):
    """Persist the failure BEFORE waiting on the still-airborne hover controller."""
    result=build_result(mission.public() if mission else None,region=region,task=task,budget=budget,
        error=error,landing_error=landing_error,recording_errors=recording_errors,record=record)
    if mission:mission.final_result=result
    try:
        if publisher:publisher.publish('landing_failed',True)
    except Exception as exc:
        recording_errors.append('Landing failure snapshot: '+str(exc))
    try:
        if mission:mission.save(folder)
        _,path=save_result(result,folder)
        print('Summary saved:',path,flush=True)
    except Exception as exc:
        recording_errors.append('Landing failure recording: '+str(exc))
        print('Landing failure recording failed:',exc,flush=True)
    result['recordingErrors']=recording_errors
    print(format_result(result),flush=True)
    print('Hover control remains active. Ctrl+C in this terminal retries validated landing; do not start another flight.',flush=True)
    return result


def parse_args(argv=None,*,default_mode='synthetic',default_budget=300,default_start='current'):
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('task_number',nargs='?',help='Dataset task ID; its Scene is selected automatically')
    p.add_argument('--mode',choices=['synthetic','observe','fly'],default=default_mode)
    p.add_argument('--region',default=None,help='Optional Scene override; checked against the task dataset')
    p.add_argument('--task',default=None,help='Dataset task ID (alternative to the positional number)')
    # p.add_argument('--budget',type=float,choices=[180,300,600],default=default_budget)
    p.add_argument('--budget', type=float, default=default_budget)
    p.add_argument('--strategy',choices=['dynamic','lawnmower','rotate'],default='dynamic')
    p.add_argument('--absent',action='store_true',help='Synthetic negative control only; never removes a real target')
    p.add_argument('--max-altitude',type=float,default=60);p.add_argument('--camera',default='0');p.add_argument('--vehicle',default='')
    p.add_argument('--takeoff-height',type=float,default=20,help='Automatic takeoff metres above calibrated ground; setup is outside the search budget')
    p.add_argument('--start-offset',type=float,default=15,help='Maximum horizontal dataset setup adjustment in metres (0..25); all map and clearance checks still apply')
    p.add_argument('--no-auto-takeoff',action='store_true',help='Require an already airborne vehicle')
    p.add_argument('--start',choices=['current','dataset'],default=None,help='current keeps the vehicle position; dataset initializes a landed simulator vehicle near the task start before automatic takeoff')
    p.add_argument('--check',action='store_true',help='Check task routing, local map and dataset takeoff corridor; no AirSim connection or flight')
    p.add_argument('--list-scenes',action='store_true',help='List all dataset scenes and task counts; no flight')
    p.add_argument('--recover',action='store_true',help='Recover the previous abandoned landing only; no new search or scene setup')
    p.add_argument('--report',type=Path,help='Print and save the final summary of an existing task JSON; no simulator connection')
    p.add_argument('--output',default=None);a=p.parse_args(argv)
    if a.task_number is not None and a.task is not None:p.error('Specify a task number once: either positional or --task')
    if a.recover and (a.task_number is not None or a.task is not None or a.check or a.report or a.list_scenes or a.absent):
        p.error('--recover is a standalone landing operation; do not combine it with a new task or reporting options')
    if a.task_number is None and a.task is None and default_mode=='fly' and a.mode!='synthetic' and not (a.report or a.list_scenes or a.recover):
        p.error('Provide a task number, for example: python search_main.py 90')
    a.task=a.task_number if a.task_number is not None else a.task if a.task is not None else '1'
    if not 0<=a.start_offset<=25:p.error('--start-offset must be 0..25 metres')
    if a.start is None:a.start=default_start if a.mode=='fly' and not a.no_auto_takeoff else 'current'
    if a.absent and a.mode!='synthetic':p.error('--absent only creates a synthetic negative fixture')
    if a.start=='dataset' and (a.mode!='fly' or a.no_auto_takeoff):p.error('--start dataset requires --mode fly and automatic takeoff')
    return a,p


def selected_task_world(root,args):
    task=load_task(root,args.task,args.region);args.region=task['region'];args.task=task['id']
    print('Task selected: %s -> %s | mode=%s | budget=%g s | start=%s'%
          (args.task,args.region,args.mode,args.budget,args.start),flush=True)
    world=scene_world(DistrictAtlas(root),args.region)
    if not world.known.any():raise ValueError('Selected Scene has no known map cells; mapping is required before flight')
    return task,world


def main(argv=None,*,default_mode='synthetic',default_budget=300,default_start='current'):
    from .shutdown_signals import ShutdownSignals
    with ShutdownSignals() as shutdown:
        return _main(argv,default_mode=default_mode,default_budget=default_budget,default_start=default_start,shutdown=shutdown)


def _main(argv=None,*,default_mode='synthetic',default_budget=300,default_start='current',shutdown):
    a,p=parse_args(argv,default_mode=default_mode,default_budget=default_budget,default_start=default_start)
    root=Path(__file__).resolve().parents[1]
    if a.recover:
        from .recover_control import recover_previous
        try:recover_previous(root,vehicle=a.vehicle,camera=a.camera,shutdown=shutdown)
        except Exception as exc:p.exit(1,'Landing recovery refused/failed: '+str(exc)+'\n')
        return
    if a.list_scenes:
        catalog=task_catalog(root)
        print('Dataset: %d tasks / %d scenes'%(catalog['taskCount'],len(catalog['scenes'])),flush=True)
        for scene in catalog['scenes']:print('%s: %d tasks; example: python search_main.py %s'%(scene['id'],scene['taskCount'],scene['taskIds'][0]),flush=True)
        print('Scene membership is read from dataset scene_id, not inferred from task-number ranges.',flush=True)
        return
    if a.report:
        try:report_record(a.report,root)
        except Exception as exc:p.exit(1,'Result report failed: '+str(exc)+'\n')
        return
    cfg=Config(budget=a.budget,max_altitude=a.max_altitude);adapter=None;mission=None;error=None;publisher=None;landing=None
    if a.check:
        try:
            cfg.validate()
            if a.mode=='synthetic':
                print('Check passed: synthetic mode; no simulator connection.',flush=True)
            else:
                task,w=selected_task_world(root,a)
                start=load_dataset_start(root,a.task,a.region)
                geometry=None
                if a.start=='dataset':
                    from .flight_start import dataset_ground_start
                    initial=start['initialNED'];home=Pose(initial[1],initial[0],-initial[2],initial[5])
                    preflight=SimpleNamespace(world=w,planner=Planner(w,Camera(),cfg,home))
                    configure_navigation(preflight)
                    _,geometry=dataset_ground_start(preflight.planner,initial,a.takeoff_height,max_offset=a.start_offset)
                print('Check passed: task/reference, Scene map and requested dataset start validated; no AirSim connection or flight.',flush=True)
                print(json.dumps(dict(task=a.task,region=a.region,budget=a.budget,mode=a.mode,start=a.start,
                    bounds=w.bounds,resolution=w.resolution,reference=task['reference'],initialNED=start['initialNED'],
                    startupBoundsExpanded=w.metadata.get('startupBoundsExpanded',False),takeoffCheck=geometry),ensure_ascii=False),flush=True)
        except Exception as exc:p.exit(1,'Task check failed: '+str(exc)+'\n')
        return
    folder=Path(a.output) if a.output else root/'coverage_runs/search'
    record=None;recording_errors=[];landing_error=None
    try:
        cfg.validate()
        if a.mode=='synthetic':
            a.region=a.region or 'Scene1'
            w=demo_world('single',2);detector=IdealSyntheticDetector(w,None if a.absent else 25*w.w+53)
            task=dict(id='synthetic',description='Synthetic visible ground target',scope='ground');policy=SearchPolicy(scope='ground')
        else:
            from .airsim_adapter import AirSimAdapter
            task,w=selected_task_world(root,a)
            detector=LocalVisualDetector(task);policy=SearchPolicy()
            # Fail before acquiring the aircraft if its detector service is down.
            detector.check_available()
            adapter=AirSimAdapter(w,vehicle=a.vehicle,camera=a.camera,control=False)
            if a.mode=='fly':
                cfg.speed=2.;cfg.sample_seconds=2.;cfg.reserve=20.
                preflight=SimpleNamespace(world=w,planner=Planner(w,Camera(),cfg,adapter.vehicle_pose()))
                configure_navigation(preflight)
                if a.start=='dataset':
                    from .scene_start import prepare_dataset_start
                    audit=root/'coverage_runs/scene-setup'/(time.strftime('%Y%m%d-%H%M%S')+'-'+uuid.uuid4().hex[:8]+'.json')
                    prepare_dataset_start(adapter,preflight.planner,load_dataset_start(root,a.task,a.region),a.takeoff_height,
                                          progress=lambda message:print(message,flush=True),audit_path=audit,max_offset=a.start_offset)
                    print('Scene setup saved:',audit,flush=True)
                adapter.start_control(planner=preflight.planner,takeoff_height=None if a.no_auto_takeoff else a.takeoff_height,
                                      progress=lambda message:print(message,flush=True))
        mission=SearchMission(w,cfg,a.strategy,adapter.vehicle_pose() if adapter else None,adapter,detector=detector,task=task,policy=policy)
        configure_navigation(mission);last_log=0.;last_plan_count=0
        publisher=LivePublisher(root,mission);publisher.publish('search',True)
        print('Live map: http://127.0.0.1:8770/?follow=cli',flush=True)
        print('Search started: region=%s task=%s budget=%g s mode=%s'%(a.region,a.task,a.budget,a.mode),flush=True)
        while mission.status not in ('complete','stopped','error'):
            mission.tick()
            if len(mission.planning_history)>last_plan_count:
                last_plan_count=len(mission.planning_history);detail=mission.planning_history[-1]
                survey=detail.get('sectorSurvey')
                if survey:
                    print('Sector survey: %d/%d basic observations; phase=%s; next=%s'%(
                        survey['servedCount'],survey['totalCount'],survey['phase'],survey['activeSector']),flush=True)
                if mission.planner.last_candidates and not detail.get('stopReason'):
                    target=mission.planner.last_candidates[0]
                    feedback=detail.get('lastViewFeedback')
                    if feedback:
                        print('Previous view: region=%s; actual new reference %.1f / predicted %.1f m2; observations=%d'%(
                            feedback['region'],feedback['actualReferenceArea'],feedback['expectedReferenceArea'],feedback['observations']),flush=True)
                    print('Next view: E %.1f / N %.1f / height %.1f m; predicted new 3D reference surface %.1f m2; kind=%s'%(
                        target['x'],target['y'],target['z'],target.get('referenceGain',target['gain']),target.get('kind','coverage_view')),flush=True)
                else:print('Planner: '+json.dumps(detail,ensure_ascii=False),flush=True)
            publisher.publish('return' if mission.returning else 'search')
            if time.monotonic()-last_log>=5 or mission.status in ('complete','stopped','error'):
                metrics=mission.surface_coverage.public()['metrics'] if mission.surface_coverage else mission.coverage.metrics()
                label='reference_3d_observed' if mission.surface_coverage else 'scanned'
                print(('elapsed=%.1f/%g s outcome=%s '+label+'=%.1f%% detector_frames=%d failures=%d')%(
                    mission.elapsed,cfg.budget,mission.search.outcome,metrics['coverage']*100,
                    mission.search.processed,mission.search.failures),flush=True)
                last_log=time.monotonic()
            if adapter:time.sleep(.1)
    except KeyboardInterrupt:
        shutdown.cleanup()
        print('Ctrl+C received: stopping search, then landing, disarming and releasing API control. Further Ctrl+C will not interrupt cleanup.',flush=True)
        error='user_stop'
        if mission:mission.finish('stopped',error)
    except Exception as exc:
        shutdown.cleanup()
        error=str(exc);print('Search/startup failed:',error,flush=True)
        if mission:mission.finish('error',error)
    finally:
        shutdown.cleanup()
        # Persist the search before landing, then append the actual landing result.
        # Display/disk failures must never bypass the aircraft cleanup.
        try:
            if adapter:adapter.close()
        except Exception as exc:
            error=error or str(exc);print('Controller close failed:',exc,flush=True)
        try:
            if mission:
                if publisher:publisher.publish('landing' if adapter and adapter.control else 'finished',True)
                record=mission.save(folder)
        except Exception as exc:
            recording_errors.append('Search recording: '+str(exc));print('Recording failed:',exc,flush=True)
        finally:
            # Includes startup failures. Saving/logging must never skip landing.
            if adapter and adapter.control:
                print('Landing and releasing API control...',flush=True)
                try:
                    landing=adapter.land(progress=lambda message:print(message,flush=True));print('Landing:',json.dumps(landing),flush=True)
                except Exception as exc:
                    landing_error=str(exc)
                    print('Landing failed; retaining hover:',exc,flush=True)
                    record_landing_failure(mission,publisher,folder,region=a.region,task=a.task,budget=a.budget,
                        error=error,landing_error=landing_error,recording_errors=recording_errors,record=record)
                    while adapter.control_worker and adapter.control_worker.is_alive():
                        try:
                            shutdown.retry_wait()
                            adapter.control_worker.join(timeout=1)
                            shutdown.cleanup()
                            if publisher:publisher.publish('landing_failed')
                        except KeyboardInterrupt:
                            shutdown.cleanup()
                            try:
                                if publisher:publisher.publish('landing',True)
                                landing=adapter.land(progress=lambda message:print(message,flush=True));landing_error=None
                                break
                            except Exception as retry:
                                landing_error=str(retry);print('Hover retained:',retry,flush=True)
                                record_landing_failure(mission,publisher,folder,region=a.region,task=a.task,budget=a.budget,
                                    error=error,landing_error=landing_error,recording_errors=recording_errors,record=record)
                    shutdown.cleanup()
                if landing and landing.get('apiControl') is False:
                    print('Shutdown complete: ground contact confirmed, disarmed, API control released.',flush=True)
        result=build_result(mission.public() if mission else None,region=a.region,task=a.task,budget=a.budget,
                            error=error,landing=landing,landing_error=landing_error,recording_errors=recording_errors,record=record)
        if mission:
            mission.final_result=result;mission.final_landing=landing
            try:
                record=mission.save(folder);result['record']=str(record)
            except Exception as exc:recording_errors.append('Final recording: '+str(exc))
        if publisher:
            try:publisher.finish(landing)
            except Exception as exc:recording_errors.append('Console final recording: '+str(exc))
        result['recordingErrors']=recording_errors
        try:
            _,summary_path=save_result(result,folder)
            print('Summary saved:',summary_path,flush=True)
        except Exception as exc:result['recordingErrors'].append('Result summary: '+str(exc))
        print(format_result(result),flush=True)
        print('Result:',json.dumps(result,ensure_ascii=False),flush=True)
        if record:print('Saved:',record,flush=True)
    if error or landing_error or recording_errors:raise SystemExit(1)


if __name__=='__main__':main()

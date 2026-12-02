from dataclasses import replace
from pathlib import Path
import json
import math
import time
import uuid
import numpy as np
from .coverage import Coverage
from .m1.camera_fov import Camera,Pose
from .m1.online_predictor import predict,confirm_depth
from .oracle import analytic_visibility
from .planner import Planner,Config
from .route_guard import ObservedObstacle,add_obstacles


class Mission:
    def __init__(self,world,config=None,strategy='dynamic',home=None,adapter=None):
        if strategy not in ('dynamic','lawnmower','rotate'): raise ValueError('Unknown strategy')
        self.world=world; self.config=config or Config(); self.config.validate()
        self.strategy=strategy; self.adapter=adapter
        z=22 if world.metadata.get('source')=='synthetic' else float(world.metadata.get('groundAssumption',0)+35)
        self.home=home or Pose(world.bounds[0]+12,(world.bounds[1]+world.bounds[3])/2,z)
        self.pose=self.home; self.camera=Camera(); self.coverage=Coverage(world)
        self.planner=Planner(world,self.camera,self.config,self.home)
        self.surface_coverage=None
        if world.metadata.get('source')=='atlas' and str(world.metadata.get('region','')).startswith('Scene'):
            from .surface_coverage import SurfaceCoverage
            from .blind_planner import BlindPlanner
            self.surface_coverage=SurfaceCoverage(world)
            self.planner=BlindPlanner(world,self.camera,self.config,self.home,self.surface_coverage)
        self.id=time.strftime('%Y%m%d-%H%M%S')+'-'+uuid.uuid4().hex[:8]
        self.elapsed=0.; self.status='ready'; self.reason=''; self.trail=[]; self.plan=[]; self.decisions=[]
        self.pending=[]; self.returning=False; self.steps=0; self.distance=0.; self.collisions=0
        self.planning_history=[];self.planning_retries=0
        self.navigation_incidents=[];self.guard_retries=0
        if adapter and adapter.control:self.planner.return_factor=2.
        self.started_wall=None; self.baseline_index=0; self.plan_times=[]
        if adapter is None and world.metadata.get('source')!='synthetic':
            self.status='preview'; self.reason='真实底图预览：启动观测后，仅真实深度确认的区域会累计覆盖。'

    def baseline(self):
        if self.strategy=='rotate':
            self.baseline_index+=1
            return replace(self.pose,yaw=(self.home.yaw+self.baseline_index*45)%360)
        x,y,X,Y=self.world.bounds; margin=self.config.clearance+self.world.resolution*2
        xs=np.linspace(x+margin,X-margin,max(3,int((X-x)/22)))
        points=[]
        for i,xx in enumerate(xs):
            ys=[y+margin,Y-margin] if i%2==0 else [Y-margin,y+margin]
            for yy in ys: points.append(Pose(float(xx),float(yy),self.home.z,0 if yy>self.pose.y else 180,-65))
        if self.baseline_index>=len(points): return None
        pose=points[self.baseline_index]; self.baseline_index+=1
        return pose

    def _clock(self):
        if self.adapter and self.started_wall: self.elapsed=time.monotonic()-self.started_wall

    def observe(self):
        observation_started=time.perf_counter() if self.adapter and self.adapter.control else None
        if self.adapter:
            pose,camera,R,depth,stamp=self.adapter.capture()
            if stamp==getattr(self,'last_stamp',None): return
            self.last_stamp=stamp; self.camera_pose=pose; self.pose=replace(self.adapter.vehicle_pose(),pitch=pose.pitch); self.camera=camera; self.planner.camera=camera
            prediction=predict(self.world,camera,pose,R); confirmed=confirm_depth(prediction,depth)
            self._clock()
            self.last_observation=dict(pose=pose,camera=camera,R=R,depth=depth,stamp=stamp,
                                       rgb=getattr(self.adapter,'latest_rgb',None),rgb_shape=getattr(self.adapter,'latest_rgb_shape',None),
                                       rgb_stamp=getattr(self.adapter,'latest_rgb_stamp',stamp))
        else:
            prediction=predict(self.world,self.camera,self.pose)
            truth=analytic_visibility(self.world,self.camera,self.pose)
            self.coverage.false_predicted+=int((prediction['visible']&~truth).sum())
            self.coverage.predicted_count+=int(prediction['visible'].sum())
            confirmed=prediction['visible']&truth
            self.last_observation=dict(pose=self.pose,camera=self.camera,R=self.camera.rotation(self.pose),
                                       depth=None,stamp=len(self.coverage.events)+1,rgb=None)
        # Search subclasses may run detection before accepting an observation.
        if not self.accept_observation(prediction,confirmed): return
        self.coverage.observe(prediction,confirmed,self.elapsed,self.pose)
        if self.adapter and self.surface_coverage:
            new=self.surface_coverage.observe(camera,pose,R,depth,self.elapsed,self.pose)
            self.surface_coverage.last_observation['detectorValid']=self.last_observation.get('detectorValid',True)
            self.planner.observed(self.pose,new)
        self.trail.append([self.pose.x,self.pose.y,self.pose.z,round(self.elapsed,3),self.pose.yaw,self.pose.pitch])
        if self.adapter and self.adapter.control:
            cost=time.perf_counter()-observation_started
            previous=getattr(self.planner,'observation_seconds',cost)
            self.planner.observation_seconds=.7*previous+.3*cost

    def accept_observation(self,prediction,confirmed): return True

    def replan_after_sector_observation(self):
        if self.returning or self.status!='running' or getattr(self,'verify_remaining',0)>0:return
        consume=getattr(self.planner,'consume_survey_replan',None)
        if consume is not None and consume():
            # Basic evidence can arrive en route. Replan there rather than
            # finishing a long trip inside an already-served sector.
            self.pending=[];self.plan=[]
            self.planner.complete_view(self.elapsed,completed=False)
            if self.adapter:self.adapter.hold()

    def planning_coverage(self): return self.coverage

    def schedule(self,target,path,returning=False):
        if not path: raise RuntimeError('No collision-free route')
        self.plan=path; self.returning=returning; self.pending=[]
        turn=self.planner.turn_time(self.pose,target)
        if turn>0: self.pending.append((replace(self.pose,yaw=target.yaw,pitch=target.pitch),turn))
        for a,b in zip(path,path[1:]):
            duration=self.planner.travel_time([a,b])
            n=max(1,int(math.ceil(duration/self.config.sample_seconds)))
            for i in range(1,n+1):
                p=np.asarray(a)+(np.asarray(b)-a)*i/n
                self.pending.append((Pose(*map(float,p),target.yaw,target.pitch),duration/n))
        if not returning: self.pending.append((target,self.config.observe_seconds))

    def finish(self,status,reason):
        self._clock()
        self.status=status; self.reason=reason; self.pending=[]; self.plan=[]

    def tick(self):
        if self.status in ('complete','stopped','error','preview'): return
        if self.status=='ready':
            self.status='running'; self.started_wall=time.monotonic()
            if not self.planner.safe_segment(self.pose.position,self.pose.position):
                raise RuntimeError('Start pose violates clearance, known-map bounds or height limits')
            self.observe()
            if self.status!='running':return
        self._clock()
        if self.elapsed>=self.config.budget:
            if self.adapter: self.adapter.hold()
            self.finish('complete','time_budget'); return
        if self.adapter and not self.adapter.control:
            self.observe()
            if self.strategy=='dynamic':
                option=self.planner.choose(self.planning_coverage(),self.pose,self.elapsed)
                self.plan=option['path'] if option else []
            return
        if not self.pending:
            if self.returning:
                self.finish('complete','returned_home'); return
            if self.strategy=='dynamic':
                option=self.planner.choose(self.planning_coverage(),self.pose,self.elapsed)
                self.plan_times.append(self.planner.last_ms)
                if self.adapter: self._clock()
                else: self.elapsed+=self.planner.last_ms/1000
                if option:
                    back=self.planner.travel_time(self.planner.path(option['pose'].position,self.home.position))
                    back*=self.planner.return_factor
                    back+=self.planner.turn_time(option['pose'],self.home)
                    if self.elapsed+option['duration']+back+self.config.reserve>self.config.budget:
                        option=None;self.planner.last_diagnostics.update(selected=None,stopReason='budget_reserved_for_return')
                self.planning_history.append(dict(t=round(self.elapsed,3),remainingSeconds=round(max(0,self.config.budget-self.elapsed),2),**self.planner.last_diagnostics))
                if option:
                    self.planning_retries=0
                    if self.adapter:self.planner.attempted.add(self.planner.view_key(option['pose']))
                    self.decisions.append(dict(t=round(self.elapsed,3),target=option['pose'].public(),
                        gain=round(option['gain'],2),seconds=round(option['duration'],2),plannerMs=round(self.planner.last_ms,2),kind=option.get('kind','coverage_view')))
                    self.schedule(option['pose'],option['path'])
                else:
                    reason=self.planner.last_diagnostics.get('stopReason','no_feasible_gain')
                    if reason=='planning_time_slice_exhausted' and self.adapter and self.planning_retries<2:
                        back=self.planner.travel_time(self.planner.path(self.pose.position,self.home.position))*self.planner.return_factor
                        if self.elapsed+back+self.config.reserve+5<self.config.budget:
                            self.planning_retries+=1;self.planner.routing_effort=self.planning_retries;self.adapter.hold();return
                    self.start_return(reason)
            else:
                planning_started=time.perf_counter()
                target=self.baseline()
                path=self.planner.path(self.pose.position,target.position) if target else None
                duration=self.planner.travel_time(path)+self.planner.turn_time(self.pose,target) + self.config.observe_seconds if target else np.inf
                back=self.planner.travel_time(self.planner.path(target.position,self.home.position)) if target else np.inf
                if target: back+=self.planner.turn_time(target,self.home)
                planning_ms=(time.perf_counter()-planning_started)*1000
                self.plan_times.append(planning_ms);self.planner.last_ms=planning_ms
                if self.adapter:self._clock()
                else:self.elapsed+=planning_ms/1000
                if target and path and self.elapsed+duration+back+self.config.reserve<=self.config.budget:
                    self.schedule(target,path)
                else: self.start_return()
        self._clock()
        if not self.pending: return
        if self.adapter and self.adapter.control and not self.returning:
            back=self.planner.path(self.pose.position,self.home.position)
            if not back:raise RuntimeError('No feasible return path')
            # Real sensor processing and setpoint settling consume wall time.
            # Reserve return time at every segment, not only at plan creation.
            return_seconds=self.planner.travel_time(back)*2+self.planner.turn_time(self.pose,self.home)+self.config.reserve
            if self.elapsed+return_seconds>=self.config.budget:
                self.start_return('budget_reserved_for_return')
                if not self.pending:return
        target,duration=self.pending.pop(0)
        if self.elapsed+duration>self.config.budget:
            self.finish('complete','time_budget'); return
        if not self.planner.safe_segment(self.pose.position,target.position):
            self.collisions+=1
            raise RuntimeError('Execution route failed clearance recheck')
        before=self.pose.position
        if self.adapter:
            try:
                self.adapter.move(target,duration,min(max(6,duration*2+2),self.config.budget-self.elapsed))
            except ObservedObstacle as exc:
                self._clock();self.pose=self.adapter.vehicle_pose()
                cells=add_obstacles(self.planner,exc.points);self.guard_retries+=1
                if hasattr(self.planner,'complete_view'):self.planner.complete_view(self.elapsed,completed=False)
                self.navigation_incidents.append(dict(t=round(self.elapsed,3),reason='live_depth_obstacle',
                    pose=self.pose.public(),blockedTarget=target.public(),updatedCells=cells,
                    obstaclePoints=exc.points[:128].tolist(),obstacleVoxels=len(exc.points)))
                self.pending=[];self.plan=[]
                print('Depth guard: observed obstacle; updated %d navigation cells, replanning.'%cells,flush=True)
                if self.returning:self.start_return('observed_obstacle_on_return')
                elif self.guard_retries>=12:self.start_return('repeated_depth_obstacles')
                return
            self.guard_retries=0
            self.observe()
            self.replan_after_sector_observation()
        else:
            self.elapsed+=duration; self.pose=target; self.observe()
        self.distance+=float(np.linalg.norm(self.pose.position-before)); self.steps+=1

    def start_return(self,reason=None):
        path=self.planner.path(self.pose.position,self.home.position)
        if not path: raise RuntimeError('No feasible return path')
        duration=self.planner.travel_time(path)+self.planner.turn_time(self.pose,self.home)
        if self.elapsed+duration>self.config.budget:
            self.finish('complete','insufficient_return_budget'); return
        if duration<.01:
            self.finish('complete','no_feasible_gain'); return
        self.schedule(self.home,path,returning=True)

    def public(self,full=False):
        metrics=self.coverage.metrics()
        if self.adapter:metrics['predictionFalsePositiveRate']=None  # no independent live truth labels
        metrics.update(elapsed=round(self.elapsed,2),budget=self.config.budget,pathLength=round(self.distance,2),
                       planningMs=round(self.planner.last_ms,1),planningTotalSeconds=round(sum(self.plan_times)/1000,3),constraintViolations=self.collisions)
        data=dict(schema=1,id=self.id,status=self.status,reason=self.reason,strategy=self.strategy,
                  mode='synthetic' if self.adapter is None and self.world.metadata.get('source')=='synthetic' else
                       ('live-control' if self.adapter and self.adapter.control else 'live-observe' if self.adapter else 'atlas-preview'),
                  pose=None if self.status=='preview' else self.pose.public(),metrics=metrics,states=self.coverage.states(),trail=self.trail,
                  plan=self.plan,candidates=self.planner.last_candidates,history=self.coverage.history,
                  decisions=self.decisions,config=vars(self.config))
        data['algorithms']=dict(occlusion='2.5D Viewshed / supercover ray traversal',
            camera='OpenCV cv2.projectPoints FoV + image quality',fusion='intersection',
            observed='AirSim DepthPlanar confirmation' if self.adapter else 'independent analytic sensor')
        if getattr(self,'final_result',None):data['finalResult']=self.final_result
        if getattr(self,'final_landing',None):data['landing']=self.final_landing
        if self.adapter:
            data['landingDiagnostics']=getattr(self.adapter,'landing_diagnostics',[])
            data['landingRecovery']=getattr(self.adapter,'landing_recovery',[])
        data['planningDiagnostics']=self.planning_history
        data['navigationIncidents']=self.navigation_incidents
        if self.adapter and getattr(self.adapter,'scene_setup_report',None):
            data['sceneSetup']=self.adapter.scene_setup_report
        if self.coverage.current:
            data['visible']=np.flatnonzero(self.coverage.current['visible']).tolist()
        if full:
            data.update(world=self.world.public(),events=self.coverage.events,firstSeen=self.coverage.first_seen.tolist(),
                        lastSeen=self.coverage.last_seen.tolist(),sampleCounts=self.coverage.count.tolist(),
                        notes=['Coverage is a grid-sampled estimate, not an exact continuous area.',
                               'Synthetic confirmations use an independent analytic AABB sensor; live uses actual DepthPlanner.',
                               'Unknown geometry remains in the target denominator.'])
            if self.adapter:
                data['controlTelemetry']=self.adapter.motion_trace
                data['flightCollision']=getattr(self.adapter,'flight_collision',None)
                data['initialCollisionTimestamp']=getattr(self.adapter,'initial_collision_stamp',None)
                data['flightStartup']=getattr(self.adapter,'startup_report',None)
        if self.surface_coverage:
            surface=self.surface_coverage.public(full)
            data['groundMetrics']=self.coverage.metrics()
            if full:data['groundEvents']=self.coverage.events
            data['metrics'].update(surface.pop('metrics'));data.update(surface)
            data['algorithms']['observed']='3D depth samples + height/normal-specific multi-sample surface confirmation'
            data['algorithms']['planning']='3D blind patches + regional waiting priority + measured reference-area feedback; DSM Viewshed is a conservative prior, not evidence'
            if getattr(self.planner,'survey',None) and self.planner.survey.enabled:
                data['sectorSurvey']=self.planner.survey.public()
                data['algorithms']['planning']='Large-sector basic observations first, then 3D blind-patch refinement; actual depth and valid detection required for sector service'
            if full:
                data['viewFeedback']=getattr(self.planner,'view_feedback',[])
                data['world']=self.surface_coverage.world.public()
                data['notes']=['Actual depth observations retain XYZ; unobserved heights and facade sides remain unknown.',
                               'Reference exterior area is sampled DSM geometry, not complete 3D area or known volume.',
                               'Missing geometry and hypothetical lower layers are excluded from reference area; whole-scene completeness is undefined.',
                               'Ground target clearance and target detection remain independent of surface observations.']
        return data

    def save(self,folder):
        folder=Path(folder); folder.mkdir(parents=True,exist_ok=True)
        path=folder/(self.id+'.json'); tmp=path.with_suffix('.tmp')
        tmp.write_text(json.dumps(self.public(full=True),ensure_ascii=False,allow_nan=False),encoding='utf-8'); tmp.replace(path)
        return path

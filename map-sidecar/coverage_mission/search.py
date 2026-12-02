"""Time-limited search decisions. No evaluator target position enters this module.

A negative result is an operational clearance, never proof of physical absence.
Ground coverage is inapplicable to facade/general targets or an unvalidated sensor.
"""
from dataclasses import dataclass, asdict,replace
from types import SimpleNamespace
from pathlib import Path
import time
import re
import numpy as np
from .mission import Mission


@dataclass
class SearchPolicy:
    scope: str = 'general'
    coverage_threshold: float = .98
    reviewed_threshold: float = .95
    max_unknown_fraction: float = .005
    confirmations: int = 2
    min_score: float = .85
    confirmation_window: float = 30.
    association_metres: float = 8.

    def validate(self):
        if self.scope not in ('ground','general'): raise ValueError('Invalid target scope')
        for value in (self.coverage_threshold,self.reviewed_threshold,self.min_score):
            if not np.isfinite(value) or not 0<value<=1: raise ValueError('Invalid search threshold')
        if not 0<=self.max_unknown_fraction<1 or self.confirmations<2 or self.confirmations>10:
            raise ValueError('Invalid search confirmation policy')
        if not 0<self.confirmation_window<=120 or not 0<self.association_metres<=30:
            raise ValueError('Invalid target association policy')


class SearchState:
    def __init__(self,world,policy,task,detector_validated=False):
        policy.validate()
        self.world,self.policy,self.task=world,policy,task
        self.detector_validated=detector_validated
        n=world.target.size
        self.inspected=np.zeros(n,bool);self.reviewed=np.zeros(n,bool)
        self.first_view=np.full((n,3),np.nan);self.stamps=set()
        self.outcome='searching';self.reason='';self.stopped_at=None
        self.history=[];self.detections=[];self.failures=0;self.processed=0
        self.detection_seconds=0.;self.candidate=None

    def stop(self,outcome,reason,t):
        if self.outcome!='searching':return
        self.outcome,self.reason,self.stopped_at=outcome,reason,float(t)

    def gates(self):
        issues=[]
        if self.policy.scope!='ground':issues.append('target_domain_includes_unmapped_facades_or_objects')
        if not self.world.metadata.get('groundVerified',False):issues.append('target_domain_mask_not_verified')
        if not self.detector_validated:issues.append('negative_detection_not_validated')
        return issues

    def observe(self,result,confirmed,pose,t,stamp,budget):
        if self.outcome!='searching' or t>=budget or stamp in self.stamps:return
        self.stamps.add(stamp)
        if not result.get('valid',False):
            self.failures+=1
            self.history.append(dict(t=round(t,3),valid=False,error=result.get('error','invalid_detection'),
                                     inspected=int(self.inspected.sum()),reviewed=int(self.reviewed.sum())))
            return
        self.processed+=1
        eligible=np.asarray(confirmed,bool)&self.world.target.ravel()&self.world.known.ravel()
        ids=np.flatnonzero(eligible&self.inspected)
        if len(ids):
            a=self.first_view[ids]
            different=(np.hypot(a[:,0]-pose.x,a[:,1]-pose.y)>=2.) | (np.abs((a[:,2]-pose.yaw+180)%360-180)>=20.)
            self.reviewed[ids[different]]=True
        new=eligible&~self.inspected
        self.first_view[new]=[pose.x,pose.y,pose.yaw];self.inspected|=eligible
        # Scores are model scores, not calibrated probabilities. Distinct frames and
        # a consistent depth-localized position are required for a positive result.
        point=result.get('pointENU');score=result.get('score',0)
        hit=result.get('present') is True and isinstance(score,(int,float)) and np.isfinite(score) and score>=self.policy.min_score
        point=np.asarray(point,float) if point is not None else np.array([])
        hit=bool(hit and point.shape==(3,) and np.isfinite(point).all())
        if hit:
            x,y,X,Y=self.world.bounds
            hit=x<=point[0]<X and y<=point[1]<Y
        if hit:
            previous=self.candidate
            count=1
            if previous and t-previous['t']<=self.policy.confirmation_window and np.linalg.norm(point-np.asarray(previous['pointENU']))<=self.policy.association_metres:
                count=previous['count']+1
            self.candidate=dict(t=round(t,3),stamp=str(stamp),count=count,score=float(score),
                                pointENU=point.tolist(),bbox=result.get('bbox'))
            if 'contextVerified' in result:self.candidate['contextVerified']=result['contextVerified']
            if 'contextEvidence' in result:self.candidate['contextEvidence']=result['contextEvidence']
            for key in ('appearanceVerified','appearanceEvidence'):
                if key in result:self.candidate[key]=result[key]
            self.detections.append(dict(self.candidate))
            if count>=self.policy.confirmations:self.stop('found','visual_multiframe_confirmation',t)
        else:self.candidate=None
        total=max(1,int(self.world.target.sum()))
        unknown=int((self.world.target&~self.world.known).sum())/total
        if not self.gates() and self.inspected.sum()/total>=self.policy.coverage_threshold and self.reviewed.sum()/total>=self.policy.reviewed_threshold and unknown<=self.policy.max_unknown_fraction:
            self.stop('cleared_no_detection','verified_domain_and_review_thresholds',t)
        self.history.append(dict(t=round(t,3),valid=True,inspected=int(self.inspected.sum()),reviewed=int(self.reviewed.sum()),
                                 contextVerified=result.get('contextVerified'),rejectionReason=result.get('rejectionReason'),
                                 contextEvidence=result.get('contextEvidence'),appearanceVerified=result.get('appearanceVerified'),
                                 appearanceEvidence=result.get('appearanceEvidence')))

    def public(self,full=False):
        total=max(1,int(self.world.target.sum()));area=self.world.resolution**2
        data=dict(objective='target_search',task=self.task,policy=asdict(self.policy),outcome=self.outcome,
                  reason=self.reason,stoppedAt=self.stopped_at,clearanceBlockedBy=self.gates(),
                  inspectedCoverage=float(self.inspected.sum()/total),reviewedCoverage=float(self.reviewed.sum()/total),
                  inspectedArea=float(self.inspected.sum()*area),reviewedArea=float(self.reviewed.sum()*area),
                  processedFrames=self.processed,failedFrames=self.failures,detectionSeconds=round(self.detection_seconds,3),
                  groundTargetArea=total*area,
                  detections=self.detections,history=self.history,
                  absenceMeaning='Operational clearance under the stated target domain and sensor validation; not proof of absence.')
        if full:data.update(inspectedCells=np.flatnonzero(self.inspected).tolist(),reviewedCells=np.flatnonzero(self.reviewed).tolist())
        return data


class SearchMission(Mission):
    def __init__(self,world,config=None,strategy='dynamic',home=None,adapter=None,*,detector,task,policy=None):
        super().__init__(world,config,strategy,home,adapter)
        self.detector=detector
        self.search=SearchState(world,policy or SearchPolicy(),task,getattr(detector,'negative_validated',False))
        self.objective='target_search'
        self.evidence=[]
        self.panorama_started=False;self.verify_hint=None;self.verify_remaining=0;self.resume_pending=[];self.last_verify=-100.
        if hasattr(self.planner,'survey'):
            self.planner.survey.enabled=bool(adapter is not None and strategy=='dynamic')
        if self.adapter and self.search.policy.scope=='general':
            # Shop signs need oblique views at useful image scale. Automatically
            # climbing toward 60 m optimizes ground area while shrinking signs.
            self.planner.search_altitudes=sorted(set([self.home.z,max(self.config.min_altitude+1,self.home.z-6)]))
            if hasattr(self.planner,'search_profile'):
                self.planner.search_profile=('facade' if re.search(
                    r'\b(sign|bank|shop|store|pharmacy|restaurant|logo)\b|招牌|银行|商店',
                    str(task.get('description','')),re.IGNORECASE) else 'general')
            self.planner.explore_no_gain=bool(self.adapter.control)

    def planning_coverage(self):
        if self.surface_coverage:return self.surface_coverage.coverage
        # Geometry seen without a successful detector pass remains worth inspecting.
        enough=self.search.inspected.sum()/max(1,self.world.target.sum())>=self.search.policy.coverage_threshold
        return SimpleNamespace(seen=self.search.reviewed if enough and not self.search.gates() else self.search.inspected)

    def accept_observation(self,prediction,confirmed):
        self._clock()
        if self.search.outcome!='searching' or self.elapsed>=self.config.budget:return False
        observation=self.last_observation
        if self.verify_hint:observation['candidateHint']=self.verify_hint
        # Keep a return margin during inference as well as during movement.
        reserve=self.config.reserve
        if self.adapter and self.adapter.control:
            route=self.planner.path(self.pose.position,self.home.position)
            if not route:raise RuntimeError('No feasible return path')
            reserve+=self.planner.travel_time(route)*2+self.planner.turn_time(self.pose,self.home)
        available=self.config.budget-self.elapsed-reserve
        if available<=.1:
            self.search.stop('inconclusive','budget_reserved_for_return',self.elapsed);return False
        started=time.perf_counter()
        try:result=self.detector.detect(observation,timeout=min(30.,available))
        except Exception as exc:result=dict(valid=False,error=type(exc).__name__+': '+str(exc)[:250])
        observation['detectorValid']=bool(result.get('valid',False))
        spent=time.perf_counter()-started;self.search.detection_seconds+=spent
        if self.adapter:self._clock()
        else:self.elapsed+=spent
        if self.elapsed>=self.config.budget:
            self.search.stop('inconclusive','time_budget',self.elapsed);return False
        if hasattr(self.world,'calibration_labels'):
            confirmed &= self.world.calibration_labels.ravel()==1
        count=len(self.search.detections)
        self.search.observe(result,confirmed,observation['pose'],self.elapsed,observation['stamp'],self.config.budget)
        if self.adapter and result.get('valid',False):
            self.planner.attempted.add(self.planner.view_key(self.pose))
        if len(self.search.detections)>count and observation.get('rgb'):
            event=self.search.detections[-1]
            event['image']=self.id+'-evidence/frame-'+str(count)+'.png'
            self.evidence.append((event,observation['rgb']))
            if len(self.evidence)>16:
                old,_=self.evidence.pop(0);old.pop('image',None)
        return True

    def observe(self):
        if self.search.outcome!='searching':
            if self.adapter:self.pose=self.adapter.vehicle_pose();self._clock()
            self.trail.append([self.pose.x,self.pose.y,self.pose.z,round(self.elapsed,3),self.pose.yaw,self.pose.pitch])
            return
        before=len(self.coverage.events);was_verifying=self.verify_remaining>0
        super().observe()
        if len(self.coverage.events)==before and self.search.outcome=='searching':return
        if self.search.outcome!='searching':
            self.pending=[]
            if not self.returning:self.start_return()
        elif was_verifying:
            self.verify_remaining-=1
            if self.verify_remaining>0:self.queue_verification()
            else:
                self.pending=self.resume_pending;self.resume_pending=[];self.verify_hint=None
                self.last_verify=self.elapsed
        elif self.search.candidate and self.search.candidate['count']<self.search.policy.confirmations:
            if self.adapter and self.elapsed-self.last_verify>10:
                self.verify_hint=dict(self.search.candidate);self.verify_remaining=3;self.resume_pending=list(self.pending)
                self.pending=[];self.queue_verification()
            else:self.pending.insert(0,(self.pose,self.config.observe_seconds))
        elif not self.panorama_started and self.adapter and self.adapter.control and self.search.policy.scope=='general' and self.strategy=='dynamic':
            self.panorama_started=True
            # Broad initial visual search uses only task scope, never a GT bearing.
            last=self.pose;self.pending=[]
            for offset in (60,120,180,240,300,360):
                target=replace(self.pose,yaw=(self.home.yaw+offset)%360,pitch=-25.)
                self.pending.append((target,self.planner.turn_time(last,target)+self.config.observe_seconds));last=target

    def queue_verification(self):
        point=np.asarray(self.verify_hint['pointENU']);origin=getattr(self,'camera_pose',self.pose).position
        delta=point-origin;yaw=float(np.degrees(np.arctan2(delta[0],delta[1]))%360)
        pitch=float(np.clip(np.degrees(np.arctan2(delta[2],max(.1,np.linalg.norm(delta[:2])))),-85,10))
        target=replace(self.pose,yaw=yaw,pitch=pitch)
        self.pending=[(target,self.planner.turn_time(self.pose,target)+self.config.observe_seconds)]

    def start_return(self,reason=None):
        if hasattr(self.planner,'complete_view'):self.planner.complete_view(self.elapsed,completed=False)
        if self.search.outcome=='searching':
            reason=reason or ('time_budget' if self.elapsed>=self.config.budget else 'no_feasible_view_or_return_reserve')
            self.search.stop('inconclusive',reason,self.elapsed)
        super().start_return(reason)

    def finish(self,status,reason):
        self._clock()
        if hasattr(self.planner,'complete_view'):self.planner.complete_view(self.elapsed,completed=False)
        if self.search.outcome=='searching':self.search.stop('inconclusive',reason,self.elapsed)
        super().finish(status,reason)

    def public(self,full=False):
        data=super().public(full);data['search']=self.search.public(full)
        data['search']['phase']='verify_candidate' if self.verify_remaining>0 and self.search.outcome=='searching' else self.search.outcome
        data['metrics']['searchStoppedAt']=self.search.stopped_at
        data['metrics']['detectionSeconds']=round(self.search.detection_seconds,3)
        data['metrics']['deadlineOverrun']=round(max(0.,self.elapsed-self.config.budget),3)
        data['timeProtocol']='Wall time for live flight, planning, image acquisition and inference; return reserve included; landing excluded. Scene initialization and takeoff are recorded separately before the search timer. Synthetic uses modeled motion plus measured planning/detection.'
        return data

    def save(self,folder):
        folder=Path(folder)
        for event,rgb in self.evidence:
            path=folder/event['image'];path.parent.mkdir(parents=True,exist_ok=True)
            path.write_bytes(rgb)
        return super().save(folder)

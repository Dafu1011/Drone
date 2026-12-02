"""First give every large sector real observations, then refine blind patches.

Sector service is scheduling evidence, never a coverage mask or absence proof.
Only ROI geometry is used; no target annotations enter this module.
"""
import numpy as np
from copy import deepcopy


class MacroSurvey:
    def __init__(self,bounds,enabled=True):
        self.bounds=np.asarray(bounds,float);size=self.bounds[2:]-self.bounds[:2]
        self.shape=np.where(size>=120.,2,1).astype(int)
        self.cell=size/self.shape;self.enabled=enabled;self.active=None;self.replan=False
        self.min_area=8.;self.min_views=2;self.min_translation=12.;self.events=[]
        self.sectors=[]
        for row in range(self.shape[1]):
            for col in range(self.shape[0]):
                lo=self.bounds[:2]+self.cell*[col,row];hi=lo+self.cell
                name=(('S' if row==0 else 'N') if self.shape[1]>1 else '')+(
                    ('W' if col==0 else 'E') if self.shape[0]>1 else '')
                self.sectors.append(dict(id=name or 'ALL',bounds=[*lo,*hi],basicObserved=False,
                    enteredAt=None,servedAt=None,observations=0,attempts=0,evidence=[]))

    def ids(self,points):
        ij=np.floor((np.asarray(points)[...,:2]-self.bounds[:2])/self.cell).astype(int)
        ij=np.clip(ij,0,self.shape-1)
        return ij[...,1]*self.shape[0]+ij[...,0]

    def key(self,point):
        xy=np.asarray(point)[:2]
        if np.any(xy<self.bounds[:2]) or np.any(xy>=self.bounds[2:]):return None
        return int(self.ids(xy))

    def core(self,key):
        b=np.asarray(self.sectors[key]['bounds']);margin=np.minimum(18.,self.cell*.1)
        return b[:2]+margin,b[2:]-margin

    def inside(self,point,key=None):
        key=self.key(point) if key is None else key
        if key is None:return False
        lo,hi=self.core(key);xy=np.asarray(point)[:2]
        return bool(np.all(xy>=lo)&np.all(xy<=hi))

    @property
    def phase(self):
        if not self.enabled:return 'disabled'
        return 'blind_refinement' if all(s['basicObserved'] for s in self.sectors) else 'sector_survey'

    def pending_mask(self,ids):
        return np.asarray([not s['basicObserved'] for s in self.sectors])[ids]

    def eligible(self,point):
        key=self.key(point)
        return key is not None and not self.sectors[key]['basicObserved'] and self.inside(point,key)

    def distinct(self,pose,key,planning=False):
        evidence=self.sectors[key]['evidence']
        if not evidence:return True
        p=evidence[-1]['pose']
        return (np.hypot(pose.x-p['x'],pose.y-p['y'])>=self.min_translation+(1. if planning else 0.) or
                abs((pose.yaw-p['yaw']+180)%360-180)>=45 or abs(pose.pitch-p['pitch'])>=20)

    def useful(self,pose):
        return self.eligible(pose.position) and self.distinct(pose,self.key(pose.position),planning=True)

    def entry(self,point,key):
        lo,hi=self.core(key)
        return np.clip(np.asarray(point)[:2],lo+2.,hi-2.)

    def begin(self,pose,elapsed):
        if self.phase!='sector_survey':self.active=None;return
        key=self.key(pose.position)
        if key is None:return
        self.active=key;self.sectors[key]['attempts']+=1

    def observe(self,pose,elapsed,local_area,detector_valid=True):
        if not self.enabled:return
        key=self.key(pose.position)
        if key is None or not self.inside(pose.position,key):return
        s=self.sectors[key]
        if s['enteredAt'] is None:s['enteredAt']=round(float(elapsed),3)
        if s['basicObserved'] or not detector_valid or local_area<self.min_area:return
        s['observations']+=1
        evidence=dict(t=round(float(elapsed),3),pose=pose.public(),localReferenceArea=round(float(local_area),3))
        if s['evidence']:
            previous=s['evidence'][-1]
            if elapsed<=previous['t'] or not self.distinct(pose,key):return
        s['evidence'].append(evidence)
        if len(s['evidence'])>=self.min_views:
            s['basicObserved']=True;s['servedAt']=round(float(elapsed),3)
            self.events.append(dict(t=s['servedAt'],sector=s['id'],kind='basic_observation_received',
                                    pose=pose.public(),coverageCredited=False))
            if key==self.active:self.replan=True

    def consume_replan(self):
        requested=self.replan;self.replan=False
        if requested:self.active=None
        return requested

    def public(self):
        return dict(phase=self.phase,shape=self.shape.tolist(),
            servedCount=sum(s['basicObserved'] for s in self.sectors),totalCount=len(self.sectors),
            activeSector=None if self.active is None else self.sectors[self.active]['id'],
            criterion=dict(minimumDistinctViews=self.min_views,minimumLocalReferenceArea=self.min_area,
                minimumTranslation=self.min_translation,alternativeYawChange=45,alternativePitchChange=20,
                vehicleMustEnterInterior=True,validDetectorRequired=True),
            meaning='Basic search opportunity only; not sector clearance, coverage or target absence.',
            sectors=deepcopy(self.sectors),events=deepcopy(self.events))

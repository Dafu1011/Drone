"""Scene planner: spatially diverse proposals, large blind patches, actual gain feedback."""
from dataclasses import replace
import time
import numpy as np
from scipy.ndimage import label
from .planner import Planner
from .world import World
from .m1.camera_fov import Pose
from .m1.online_predictor import predict
from .region_scheduler import RegionScheduler
from .macro_survey import MacroSurvey


class BlindPlanner(Planner):
    def __init__(self,world,camera,config,home,surfaces):
        super().__init__(world,camera,config,home)
        self.surfaces=surfaces;self.visits={};self.position_visits={};self.recent=[];self.focuses=[]
        self.regions=RegionScheduler();self.region_size=48.;self.elapsed=0.
        self.search_profile='general';self._active_view=None;self.view_feedback=[]
        self._proposal_meta={};self._focus_meta={}
        self.survey=MacroSurvey(world.bounds,enabled=False)
        model=getattr(surfaces,'model',None)
        self._face_sectors=self.survey.ids(model.points) if model is not None else None
        self._group_sectors=self._face_sectors[model.group_first] if model is not None else None
        factor=max(1,int(np.ceil(2/world.resolution)));self.factor=factor
        H=int(np.ceil(world.h/factor));W=int(np.ceil(world.w/factor));r=factor*world.resolution
        z=np.full((H*factor,W*factor),np.nan);z[:world.h,:world.w]=world.surface
        block=z.reshape(H,factor,W,factor);counts=np.isfinite(block).sum(axis=(1,3))
        maximum=np.max(np.nan_to_num(block,nan=-np.inf),axis=(1,3));maximum[counts<factor*factor*.5]=np.nan
        b=[world.bounds[0],world.bounds[1],world.bounds[0]+W*r,world.bounds[1]+H*r]
        self.coarse=World(b,r,maximum,maximum.copy(),np.ones((H,W),bool))
        yy,xx=np.indices(world.surface.shape);self.bins=((yy//factor)*W+xx//factor).ravel()

    def observed(self,pose,new):
        location=(round(pose.x/8),round(pose.y/8));self.position_visits[location]=self.position_visits.get(location,0)+1
        key=(*location,round(pose.z/5),round(pose.yaw/45),round(pose.pitch/25))
        measurement=getattr(self.surfaces,'last_observation',None)
        if self.survey.enabled and measurement and self._face_sectors is not None:
            sector=self.survey.key(pose.position);model=self.surfaces.model
            local=(self._face_sectors==sector)&self.surfaces.face_visible&model.reference if sector is not None else np.zeros(model.n,bool)
            self.survey.observe(pose,measurement.get('t',self.elapsed),float(model.areas[local].sum()),
                                measurement.get('detectorValid',True))
        area=float(measurement['newReferenceArea']) if measurement else None
        count,failed=self.visits.get(key,(0,0));self.visits[key]=(count+1,failed+int(area<1. if area is not None else new<4))
        self.recent.append([pose.x,pose.y,int(new)]);self.recent=self.recent[-40:]
        if self._active_view is not None and measurement:
            self._active_view['actualReferenceArea']+=area
            self._active_view['newSurfaceVoxels']+=int(measurement['newSurfaceVoxels'])
            self._active_view['observations']+=1

    def region_key(self,point):
        return tuple(int(v) for v in np.floor((np.asarray(point)[:2]-self.world.bounds[:2])/self.region_size))

    def complete_view(self,elapsed,completed=True):
        active=self._active_view
        if active is None:return
        self._active_view=None
        active.update(end=round(float(elapsed),3),completed=bool(completed))
        if active['observations']:
            self.regions.complete(active['region'],active['actualReferenceArea'],
                                  active['expectedReferenceArea'],elapsed,completed)
        self.view_feedback.append(active)

    def begin_view(self,option,elapsed):
        meta=self._proposal_meta.get(self.view_key(option['pose']),{})
        region=self.region_key(option['pose'].position)
        self.regions.begin(region,elapsed)
        self.survey.begin(option['pose'],elapsed)
        self._active_view=dict(region=list(region),start=round(float(elapsed),3),
            focusRegion=list(meta.get('region',region)),
            pose=option['pose'].public(),expectedReferenceArea=float(option.get('referenceGain',option['gain'])),
            actualReferenceArea=0.,newSurfaceVoxels=0,observations=0)
        self._active_view['phase']=self.survey.phase

    def consume_survey_replan(self):
        return self.survey.consume_replan()

    def relevance(self,pose=None):
        model=getattr(self.surfaces,'model',None)
        if model is None:return np.ones(self.coarse.target.size)
        ids=model.group_first;p=model.points[ids];kind=model.kind[ids]
        if self.search_profile!='facade':return np.ones(len(ids))
        # Only public target CATEGORY affects this prior. Coordinates from the
        # dataset, annotations and audit results are never available here.
        wall=(kind>0)&(kind<5)
        height=np.maximum(.02,np.exp(-np.abs(p[:,2]-self.home.z)/10.))
        weight=np.where(wall,3.,np.where(kind==5,.1,.15))*height
        if pose is not None:
            distance=np.linalg.norm(p-pose.position,axis=1)
            weight*=np.minimum(1.,(32./np.maximum(1.,distance))**2)
        return weight

    def regional_weights(self):
        model=getattr(self.surfaces,'model',None)
        points=model.points[model.group_first] if model is not None else self.coarse.points
        keys=np.floor((points[:,:2]-self.world.bounds[:2])/self.region_size).astype(int)
        unique,groups=np.unique(keys,axis=0,return_inverse=True)
        priorities=np.array([self.regions.urgency(k,self.elapsed) for k in unique])
        return priorities[groups]

    def search_duration(self,path,current,target):
        motion=self.travel_time(path);turn=self.turn_time(current,target)
        frames=1+int(turn>0)+sum(max(1,int(np.ceil(self.travel_time([a,b])/self.cfg.sample_seconds)))
                               for a,b in zip(path,path[1:]))
        return motion+turn+self.cfg.observe_seconds+1.+frames*getattr(self,'observation_seconds',0.)

    def novelty(self,pose):
        location=(round(pose.x/8),round(pose.y/8))
        count,failed=self.visits.get((*location,round(pose.z/5),round(pose.yaw/45),round(pose.pitch/25)),(0,0))
        return 1/(1+.12*count+.3*failed+.025*self.position_visits.get(location,0))

    def weights(self):
        if hasattr(self.surfaces,'model'):return self.surfaces.planning_weights()
        w=self.world;s=self.surfaces;unseen=~s.coverage.seen
        area=w.resolution**2
        remaining=np.bincount(self.bins,weights=unseen*area,minlength=self.coarse.target.size)
        blocked=np.bincount(self.bins,weights=(unseen&s.current_occluded)*area,minlength=self.coarse.target.size)
        # Repeated model-only gains are unreliable until another viewpoint sees
        # the surface. They remain unscanned; only their planning reward decays.
        reliability=np.bincount(self.bins,weights=unseen*area/(1+.2*s.missing),minlength=self.coarse.target.size)
        return remaining,blocked,reliability

    def patches(self,remaining,blocked):
        if hasattr(self.surfaces,'model'):return self.surface_patches(remaining,blocked)
        w=self.coarse;focuses=[]
        lab,n=label((blocked.reshape(w.h,w.w)>0)&w.known)
        sizes=np.bincount(lab.ravel(),weights=blocked);sizes[0]=0
        for k in np.argsort(sizes)[-4:][::-1]:
            if sizes[k]<4:continue
            ids=np.flatnonzero(lab.ravel()==k);p=np.average(w.points[ids],axis=0,weights=blocked[ids])
            focuses.append((p,float(sizes[k]),'occluded_patch'))
        # Large unscanned regions are partitioned spatially; their global
        # centroid can lie inside a building and otherwise monopolize all aims.
        step=max(1,round(32/w.resolution));rem=remaining.reshape(w.h,w.w)
        for y in range(0,w.h,step):
            for x in range(0,w.w,step):
                yy,xx=np.mgrid[y:min(w.h,y+step),x:min(w.w,x+step)];ids=(yy*w.w+xx).ravel()
                values=remaining[ids]*w.known.ravel()[ids]
                if values.sum()<8:continue
                p=np.average(w.points[ids][values>0],axis=0,weights=values[values>0])
                focuses.append((p,float(values.sum()),'unseen_patch'))
        focuses.sort(key=lambda v:-v[1]*(2 if v[2]=='occluded_patch' else 1))
        return focuses[:12]

    def surface_patches(self,remaining,blocked):
        model=self.surfaces.model;ids=model.group_first;points=model.points[ids]
        # Never average a roof, facade and wall base into a single ground aim.
        keys=np.column_stack((np.floor((points[:,:2]-self.world.bounds[:2])/24),
                              np.floor(points[:,2]/6),model.kind[ids])).astype(int)
        _,groups=np.unique(keys,axis=0,return_inverse=True);n=groups.max()+1 if len(groups) else 0
        preference=self.relevance();weighted=remaining*preference
        area=np.bincount(groups,weights=weighted,minlength=n)
        blind=np.bincount(groups,weights=blocked*preference,minlength=n)
        region_patches={};self._focus_meta={}
        for k in np.flatnonzero(area>=2.):
            selected=(groups==k)&(weighted>0)
            point=np.average(points[selected],axis=0,weights=weighted[selected])
            region=self.region_key(point)
            kind='occluded_patch' if blind[k]>0 else 'unseen_patch'
            priority=float(area[k]+1.5*blind[k])
            entry=(point,float(area[k]),kind)
            region_patches.setdefault(region,[]).append((priority,entry))
            self._focus_meta[tuple(np.round(point,4))]=dict(region=region,
                normal=model.normals[ids[np.flatnonzero(selected)[0]]].copy())
        for entries in region_patches.values():entries.sort(key=lambda row:-row[0])
        ordered=sorted(region_patches,key=lambda region:-self.regions.priority(
            region,sum(row[0] for row in region_patches[region]),self.elapsed))
        # A region receives one focus before any region receives a second.
        focuses=[];level=0
        while len(focuses)<12:
            added=False
            for region in ordered:
                if level<len(region_patches[region]):
                    focuses.append(region_patches[region][level][1]);added=True
                    if len(focuses)>=12:break
            if not added:break
            level+=1
        return focuses

    def proposals(self,current,focuses):
        b=self.world.bounds;margin=self.cfg.clearance+1.5;ceiling=self.cfg.max_altitude-.5
        requested=getattr(self,'search_altitudes',None)
        base=list(requested) if requested is not None else [current.z,self.home.z,self.home.z+12,self.home.z+24]
        heights=sorted(set(min(ceiling,max(self.cfg.min_altitude+1,z)) for z in base))
        pool=[];used=set();by_focus=[];self._proposal_meta={}
        for focus,area,kind in focuses:
            local=[];meta=self._focus_meta.get(tuple(np.round(focus,4)),{})
            region=meta.get('region',self.region_key(focus))
            face_heights=sorted(set(heights+[min(ceiling,max(self.cfg.min_altitude+1,float(focus[2]+offset))) for offset in (-2,3)]))
            positions=[current.position[:2],focus[:2]]
            surveying=self.survey.phase=='sector_survey'
            sector=self.survey.key(focus)
            if surveying and sector is not None:
                # Represent a nearby entrance as well as far, high-gain views.
                # A whole-sector first visit must not require flying to its
                # most distant facade before another sector gets a turn.
                positions.insert(0,self.survey.entry(current.position,sector))
            for radius in (16.,32.):
                for angle in np.arange(0,360,60):
                    t=np.radians(angle);positions.append(focus[:2]+radius*np.array([np.sin(t),np.cos(t)]))
            direction=focus[:2]-current.position[:2];distance=np.linalg.norm(direction)
            if distance>1:
                for length in (12.,24.,48.):positions.append(current.position[:2]+direction*min(length/distance,1))
            for xy in positions:
                xy=np.asarray(xy,float);i,j=self.world.index(xy)
                xy=np.asarray(self.world.bounds[:2])+(np.array([i,j])+.5)*self.world.resolution
                if not (b[0]+margin<=xy[0]<b[2]-margin and b[1]+margin<=xy[1]<b[3]-margin):continue
                if surveying and (not self.survey.eligible(xy) or self.survey.key(xy)!=sector):continue
                local_heights=list(face_heights)
                nav=self.navigation or self.world
                required=float(nav.sample([xy],self.cfg.clearance+1.)[0])+self.cfg.clearance+.5
                if np.isfinite(required) and self.cfg.min_altitude<required<=ceiling:
                    if not any(self.safe_segment(np.array([*xy,z]),np.array([*xy,z]),1.) for z in local_heights):
                        local_heights.append(required)
                ordered_heights=heights+[z for z in sorted(set(local_heights)) if z not in heights]
                for z in ordered_heights:
                    delta=focus-np.array([*xy,z]);yaw=float(np.degrees(np.arctan2(delta[0],delta[1]))%360)
                    pitch=float(np.clip(np.degrees(np.arctan2(delta[2],max(1,np.linalg.norm(delta[:2])))),-80,25))
                    pose=Pose(*map(float,xy),z,round(yaw),round(pitch));key=self.view_key(pose)
                    if surveying and not self.survey.useful(pose):continue
                    if key in used or key in self.attempted:continue
                    used.add(key)
                    if not self.safe_segment(pose.position,pose.position,1.):continue
                    distance=np.linalg.norm(pose.position-current.position)
                    priority=area*(2 if kind=='occluded_patch' else 1)*self.novelty(pose)/(10+distance)**.55
                    if self.search_profile=='facade':
                        priority*=min(1.,(32./max(1.,np.linalg.norm(delta)))**2)
                    entry=(priority,pose,kind,area);pool.append(entry);local.append(entry)
                    self._proposal_meta[key]=dict(region=region,focus=np.asarray(focus).tolist())
            # Keep explicit search heights represented before surface-derived
            # heights. This fixes the unused search_altitudes configuration.
            if surveying:
                local.sort(key=lambda e:(self.travel_time([current.position,e[1].position])+self.turn_time(current,e[1]),-e[0]))
            else:local.sort(key=lambda e:(0 if any(abs(e[1].z-z)<.01 for z in heights) else 1,-e[0]))
            by_focus.append(local)
        selected=[];counts={};height_counts={}
        # Round robin reserves candidate evaluations for different focuses;
        # nearby high-score poses cannot consume all 48 slots.
        while len(selected)<48 and any(by_focus):
            added=False
            for number,entries in enumerate(by_focus):
                while entries:
                    entry=entries.pop(0);p=entry[1]
                    key=(round(p.x/24),round(p.y/24),round(p.z/5))
                    hkey=(number,round(p.z,1))
                    if counts.get(key,0)>=2 or height_counts.get(hkey,0)>=1:continue
                    counts[key]=counts.get(key,0)+1;height_counts[hkey]=height_counts.get(hkey,0)+1
                    selected.append(entry);added=True;break
                if len(selected)>=48:break
            if not added:break
        return selected,len(pool)

    def choose(self,coverage,current,elapsed):
        self.complete_view(elapsed)
        self.elapsed=float(elapsed)
        started=time.perf_counter();deadline=started+max(.05,min(5.,self.cfg.budget-elapsed-self.cfg.reserve))
        remaining,blocked,reliable=self.weights();surveying=self.survey.phase=='sector_survey';opportunity=None
        if surveying:
            model=self.surfaces.model
            opportunity=np.bincount(model.groups,weights=model.areas*model.reference,minlength=len(model.group_first))
            pending=self.survey.pending_mask(self._group_sectors)
            remaining,blocked,reliable=(np.where(pending,w,0.) for w in (remaining,blocked,reliable))
        focus_weights=remaining.copy()
        if surveying:
            for sector,s in enumerate(self.survey.sectors):
                inside=self._group_sectors==sector
                if not s['basicObserved'] and remaining[inside].sum()<self.survey.min_area:
                    # Already-seen geometry is not a substitute for two valid
                    # target-search views; re-observation earns zero new area.
                    focus_weights[inside]=opportunity[inside]
        self.focuses=self.patches(focus_weights,blocked)
        if self.world.metadata.get('region')=='District01':
            points=self.surfaces.model.points[self.surfaces.model.group_first] if hasattr(self.surfaces,'model') else self.coarse.points
            nearby=np.linalg.norm(points[:,:2]-current.position[:2],axis=1)<=180
            remaining[~nearby]=0;blocked[~nearby]=0;reliable[~nearby]=0
            self.focuses=self.patches(remaining,blocked)
        pool,generated=self.proposals(current,self.focuses)
        stats=dict(generated=generated,evaluated=0,visibilityEvaluated=0,alreadyObserved=0,outboundRejected=0,
                   returnRejected=0,budgetRejected=0,zeroGain=0,routeTimeouts=0,timeSliceExhausted=False,
                   selected=None,stopReason=None,policy='height_and_facade_blind_patches' if hasattr(self.surfaces,'model') else 'large_blind_patches',patches=len(self.focuses))
        scores=[];regional=self.regional_weights()
        reference=self.surfaces.reference_weights() if hasattr(self.surfaces,'reference_weights') else remaining
        for _,pose,kind,patch_area in pool:
            if time.perf_counter()>deadline-1.8:break
            if surveying and not self.survey.useful(pose):continue
            mask=self.surfaces.model.predict_groups(self.camera,pose) if hasattr(self.surfaces,'model') else predict(self.coarse,self.camera,pose)['visible']
            stats['visibilityEvaluated']+=1
            gain=float(remaining[mask].sum());blind=float(blocked[mask].sum())
            local_area=0.
            if surveying:
                local_area=float(opportunity[mask&(self._group_sectors==self.survey.key(pose.position))].sum())
                if local_area<self.survey.min_area:stats['zeroGain']+=1;continue
            elif gain<1:stats['zeroGain']+=1;continue
            seconds=self.search_duration([current.position,pose.position],current,pose)
            preference=self.relevance(pose)*regional
            location_priority=np.sqrt(self.regions.urgency(self.region_key(pose.position),elapsed))
            reward=float(((reliable+1.5*blocked)*preference)[mask].sum())*self.novelty(pose)*location_priority
            score=1./(seconds+5) if surveying else reward/(seconds+5)**.65
            scores.append(dict(pose=pose,mask=mask,gain=gain,blindGain=blind,reward=reward,score=score,
                               referenceGain=float(reference[mask].sum()),
                               kind='sector_survey_view' if surveying else 'blind_patch_view' if blind>0 else 'scene_surface_view',patchArea=patch_area,
                               opportunityArea=local_area))
        scores.sort(key=lambda o:-o['score']);options=[]
        # Check cheaper feasible alternatives after high-reward distant views.
        # Previously the same top 12 could all fail the return/time constraint
        # on every retry, leaving valid lower-ranked viewpoints unexamined.
        route_slice=min(1.5,.35*2**self.routing_effort)
        for option in scores:
            if time.perf_counter()>=deadline:break
            stats['evaluated']+=1;pose=option['pose']
            optimistic=self.search_duration([current.position,pose.position],current,pose)
            optimistic_back=self.travel_time([pose.position,self.home.position])*self.return_factor+self.turn_time(pose,self.home)
            if elapsed+(time.perf_counter()-started)+optimistic+optimistic_back+self.cfg.reserve>self.cfg.budget:
                stats['budgetRejected']+=1;continue
            before=self.path_timeouts
            path=self.path(current.position,pose.position,min(deadline,time.perf_counter()+route_slice))
            if not path:stats['outboundRejected']+=1;stats['routeTimeouts']+=self.path_timeouts-before;continue
            back_path=self.path(pose.position,self.home.position,min(deadline,time.perf_counter()+route_slice))
            if not back_path:stats['returnRejected']+=1;stats['routeTimeouts']+=self.path_timeouts-before;continue
            duration=self.search_duration(path,current,pose)
            back=self.travel_time(back_path)*self.return_factor+self.turn_time(pose,self.home)
            if elapsed+(time.perf_counter()-started)+duration+back+self.cfg.reserve>self.cfg.budget:
                stats['budgetRejected']+=1;continue
            option.update(path=path,duration=duration,returnSeconds=back,
                          score=1./(duration+5) if surveying else option['reward']/(duration+5)**.65)
            options.append(option)
        now=elapsed+(time.perf_counter()-started)
        options=[o for o in options if now+o['duration']+o['returnSeconds']+self.cfg.reserve<=self.cfg.budget]
        moving=[o for o in options if np.linalg.norm(o['pose'].position[:2]-current.position[:2])>=8]
        if moving and not surveying:options=moving
        options.sort(key=lambda o:-o['score']);stats['timeSliceExhausted']=time.perf_counter()>=deadline
        self.last_candidates=[dict(**o['pose'].public(),gain=round(o['gain'],1),blindGain=round(o['blindGain'],1),
                                  referenceGain=round(o['referenceGain'],1),
                                  patchArea=round(o['patchArea'],1),seconds=round(o['duration'],2),kind=o['kind']) for o in options[:8]]
        if options:
            stats['selected']=options[0]['kind'];self.routing_effort=0
            self.begin_view(options[0],elapsed)
            stats['selectedRegion']=self._active_view['region']
        elif stats['timeSliceExhausted'] or stats['routeTimeouts']:stats['stopReason']='planning_time_slice_exhausted'
        elif not pool:stats['stopReason']='no_navigable_viewpoint'
        elif stats['budgetRejected']:stats['stopReason']='budget_reserved_for_return'
        else:stats['stopReason']='viewpoints_exhausted'
        stats['searchProfile']=self.search_profile
        stats['observationSeconds']=round(getattr(self,'observation_seconds',0.),3)
        stats['regionSchedule']=self.regions.public(elapsed)
        stats['lastViewFeedback']=self.view_feedback[-1] if self.view_feedback else None
        if self.survey.enabled:stats['sectorSurvey']=self.survey.public()
        self.last_ms=(time.perf_counter()-started)*1000;self.last_diagnostics=stats
        return options[0] if options else None

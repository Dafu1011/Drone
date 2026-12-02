from dataclasses import dataclass
import heapq
import math
import time
import numpy as np
from scipy.ndimage import label
from .m1.camera_fov import Pose
from .m1.online_predictor import predict

@dataclass
class Config:
    budget: float = 120
    speed: float = 6
    climb_speed: float = 3
    yaw_rate: float = 60
    observe_seconds: float = 1
    clearance: float = 3
    min_altitude: float = 10
    max_altitude: float = 60
    reserve: float = 3
    spacing: float = 24
    sample_seconds: float = 1
    obstacle_height_margin: float = 6

    def validate(self):
        if not all(np.isfinite(v) for v in vars(self).values()): raise ValueError('Non-finite mission settings')
        if not 10<=self.budget<=3600 or not .2<=self.speed<=15 or not .2<=self.climb_speed<=8:
            raise ValueError('Invalid budget or speed')
        if not 0<self.clearance<self.min_altitude<self.max_altitude<=200: raise ValueError('Invalid altitude/clearance')
        if self.yaw_rate<=0 or self.spacing<5 or self.sample_seconds<=0 or self.observe_seconds<=0 or self.reserve<0:
            raise ValueError('Invalid planning settings')
        if not 0<=self.obstacle_height_margin<=30:raise ValueError('Invalid obstacle height uncertainty margin')

class Planner:
    def __init__(self,world,camera,config,home):
        self.world,self.camera,self.cfg,self.home=world,camera,config,home
        config.validate(); self.cache={}; self.route_cache={}; self.last_ms=0; self.last_candidates=[];self.navigation=None;self.attempted=set()
        self.last_diagnostics={};self.path_timeouts=0;self.routing_effort=0;self.explore_no_gain=False;self.return_factor=1.

    def expired(self,deadline):
        if deadline is not None and time.perf_counter()>=deadline:
            self.path_timeouts+=1;return True
        return False

    def view_key(self,pose):
        values=np.round([pose.x,pose.y,pose.z,pose.yaw%360,pose.pitch],1)
        return tuple(np.round(values/[5,5,5,15,10]).astype(int))

    def safe_segment(self,a,b,tracking_margin=0.):
        a=np.asarray(a,float); b=np.asarray(b,float)
        tolerance=.25 if self.navigation is not None else 0.
        if min(a[2],b[2])<self.cfg.min_altitude-tolerance or max(a[2],b[2])>self.cfg.max_altitude+tolerance: return False
        nav=self.navigation or self.world
        n=max(2,int(np.ceil(np.linalg.norm(b-a)/(nav.resolution*.4)))+1)
        points=np.linspace(a,b,n); z=nav.sample(points[:,:2],self.cfg.clearance+tracking_margin)
        return bool(np.all(np.isfinite(z)&(points[:,2]>=z+self.cfg.clearance)))

    def path(self,start,end,deadline=None):
        key=tuple(np.round(np.r_[start,end],3))
        if key in self.route_cache: return self.route_cache[key]
        start,end=np.asarray(start,float),np.asarray(end,float)
        margin=1. if self.navigation is not None else 0.
        route_safe=lambda a,b:self.safe_segment(a,b,margin)
        if not route_safe(end,end):self.route_cache[key]=None;return None
        if not route_safe(start,start):
            # Rejoin the planning margin from a measured start only through a
            # short connector that still passes the original hard clearance.
            if not self.safe_segment(start,start):return None
            nav=self.navigation or self.world;ix,iy=nav.index(start[:2]);radius=int(np.ceil(3/nav.resolution))
            anchors=[]
            for y in range(max(0,iy-radius),min(nav.h,iy+radius+1)):
                for x in range(max(0,ix-radius),min(nav.w,ix+radius+1)):
                    point=np.array([nav.bounds[0]+(x+.5)*nav.resolution,nav.bounds[1]+(y+.5)*nav.resolution,start[2]])
                    distance=np.linalg.norm(point-start)
                    if distance<=3 and route_safe(point,point) and self.safe_segment(start,point):anchors.append((distance,point))
            for _,point in sorted(anchors,key=lambda item:item[0]):
                if self.expired(deadline):return None
                tail=self.path(point,end,deadline)
                if tail:
                    result=[start.tolist()]+tail;self.route_cache[key]=result;return result
            return None
        # A clear cruise-height corridor followed by a vertical descent is often
        # both shorter and much cheaper to find than descending before A*. All
        # segments keep the same inflated clearance checks as the grid search.
        cruise=np.array([end[0],end[1],start[2]])
        if route_safe(start,end): result=[start.tolist(),end.tolist()]
        elif route_safe(start,cruise) and route_safe(cruise,end):
            result=[start.tolist(),cruise.tolist(),end.tolist()]
        else:
            # A measured pose can be above a roof while the home is lower.
            # Descending at the start is then impossible, but routing at the
            # current (or a higher) altitude and descending at home is feasible.
            # Every vertical connector and grid edge uses the same clearance.
            base=max(start[2],end[2]);ceiling=self.cfg.max_altitude-(.5 if self.navigation is not None else 0.)
            heights=list(dict.fromkeys([end[2],base,min(ceiling,base+6),min(ceiling,base+12)]))
            result=None
            # Test cheap, clearance-checked cruise corridors at every layer
            # before spending the routing slice on a low-altitude detour. A
            # grid timeout must not hide an immediately feasible upper route.
            for height in heights:
                if self.expired(deadline):return None
                elevated=np.array([start[0],start[1],height]);destination=np.array([end[0],end[1],height])
                if route_safe(start,elevated) and route_safe(elevated,destination) and route_safe(destination,end):
                    result=[start.tolist(),elevated.tolist(),destination.tolist(),end.tolist()];break
            for height in heights:
                if result:break
                if self.expired(deadline):return None
                elevated=np.array([start[0],start[1],height]);destination=np.array([end[0],end[1],height])
                if not route_safe(start,elevated) or not route_safe(destination,end):continue
                if route_safe(elevated,destination):
                    result=[start.tolist(),elevated.tolist(),destination.tolist(),end.tolist()];break
                nav=self.navigation or self.world
                step=max(2.,nav.resolution*2); x0,y0,X,Y=nav.bounds;offset=nav.resolution*.5
                # Cell-corner waypoints have zero tolerance to sub-cell tracking
                # drift into an unknown/blocked neighbour. Plan at cell centres.
                def snap(p): return (round((p[0]-x0-offset)/step),round((p[1]-y0-offset)/step))
                def point(k): return np.array([x0+offset+k[0]*step,y0+offset+k[1]*step,height])
                def connectors(position):
                    centre=snap(position);result=[]
                    for dx in (-1,0,1):
                        for dy in (-1,0,1):
                            key=(centre[0]+dx,centre[1]+dy);xyz=point(key)
                            if route_safe(position,xyz):result.append((key,float(np.linalg.norm(position-xyz))))
                    return result
                starts=connectors(elevated);goals=dict(connectors(destination))
                if starts and goals:
                    cost=dict(starts);parent={k:None for k in cost};visited=set()
                    queue=[(v+float(np.linalg.norm(point(k)-destination)),k) for k,v in starts];heapq.heapify(queue)
                    while queue:
                        if self.expired(deadline): return None
                        _,u=heapq.heappop(queue)
                        if u in visited: continue
                        visited.add(u)
                        if u in goals:
                            keys=[u]
                            while parent[keys[-1]] is not None:keys.append(parent[keys[-1]])
                            result=[start.tolist(),elevated.tolist()]+[point(k).tolist() for k in reversed(keys)]+[destination.tolist(),end.tolist()]
                            break
                        for dx,dy in [(1,0),(-1,0),(0,1),(0,-1)]:
                            v=(u[0]+dx,u[1]+dy)
                            if v in visited or not (0<=offset+v[0]*step<X-x0 and 0<=offset+v[1]*step<Y-y0): continue
                            if cost.get(v,np.inf)<=cost[u]+step or not route_safe(point(u),point(v)): continue
                            cost[v]=cost[u]+step; parent[v]=u
                            heapq.heappush(queue,(cost[v]+float(np.linalg.norm(point(v)-destination)),v))
                if result:break
        if result:
            # Greedy line-of-sight simplification, with the same collision checks.
            simple=[result[0]]; i=0
            while i<len(result)-1:
                j=len(result)-1
                while j>i+1 and not route_safe(result[i],result[j]): j-=1
                simple.append(result[j]); i=j
            result=simple
        self.route_cache[key]=result
        return result

    def travel_time(self,path):
        if path is None: return np.inf
        return sum(max(np.linalg.norm(np.subtract(b[:2],a[:2]))/self.cfg.speed,abs(b[2]-a[2])/self.cfg.climb_speed)
                   for a,b in zip(path,path[1:]))

    def turn_time(self,a,b): return abs((b.yaw-a.yaw+180)%360-180)/self.cfg.yaw_rate+abs(b.pitch-a.pitch)/self.cfg.yaw_rate

    def visibility(self,pose):
        key=tuple(vars(pose).values())
        if key not in self.cache:
            if len(self.cache)>256: self.cache.pop(next(iter(self.cache)))
            self.cache[key]=predict(self.world,self.camera,pose)['visible']
        return self.cache[key]

    def candidates(self,coverage,current):
        remaining=(self.world.target.ravel()&~coverage.seen).reshape(self.world.h,self.world.w)
        district=self.world.metadata.get('region')=='District01'
        if district:
            nearby=np.linalg.norm(self.world.points[:,:2]-current.position[:2],axis=1)<160
            remaining=remaining&nearby.reshape(remaining.shape)
        lab,n=label(remaining); sizes=np.bincount(lab.ravel()); sizes[0]=0
        focuses=[]
        for k in np.argsort(sizes)[-3:][::-1]:
            if not sizes[k]: continue
            ids=np.flatnonzero(lab.ravel()==k); focuses.append(self.world.points[ids].mean(axis=0))
        if not focuses: return []
        x,y,X,Y=self.world.bounds; margin=self.cfg.clearance+self.world.resolution*2
        if district:
            x,y,X,Y=max(x,current.x-100),max(y,current.y-100),min(X,current.x+100),min(Y,current.y+100)
            margin=self.cfg.clearance+5
        positions=[(current.x,current.y)]
        if self.navigation is not None:
            # Local 8/16/24 m steps keep narrow corridors represented even when
            # no point of the global 24 m lattice lands inside them.
            for radius in (8.,16.,24.):
                for angle in np.arange(0,360,45):
                    radians=np.radians(angle);px=current.x+radius*np.sin(radians);py=current.y+radius*np.cos(radians)
                    if x+margin<=px<X-margin and y+margin<=py<Y-margin:
                        ix,iy=self.navigation.index([px,py]);r=self.navigation.resolution
                        positions.append((self.navigation.bounds[0]+(ix+.5)*r,self.navigation.bounds[1]+(iy+.5)*r))
        positions += [(float(a),float(b)) for a in np.linspace(x+margin,X-margin,max(3,int((X-x)/self.cfg.spacing)))
                      for b in np.linspace(y+margin,Y-margin,max(3,int((Y-y)/self.cfg.spacing)))]
        ceiling=self.cfg.max_altitude-(.5 if self.navigation is not None else 0)
        heights=sorted(set([min(ceiling,float(current.z)), min(ceiling,max(current.z+12,self.cfg.min_altitude))]))
        if hasattr(self,'search_altitudes'):heights=[min(ceiling,max(self.cfg.min_altitude,z)) for z in self.search_altitudes]
        candidates=[]
        if self.navigation is not None:positions=sorted(set(positions),key=lambda p:np.linalg.norm(np.asarray(p)-current.position[:2]))
        for px,py in positions:
            for z in heights:
                if not self.safe_segment([px,py,z],[px,py,z],1. if self.navigation is not None else 0.): continue
                focus=min(focuses,key=lambda f:np.linalg.norm(f[:2]-[px,py]))
                dx,dy=focus[:2]-[px,py]
                yaw=float(np.degrees(np.arctan2(dx,dy))%360)
                pitch=float(np.clip(np.degrees(np.arctan2(focus[2]-z,max(1,np.hypot(dx,dy)))),-85,-25))
                candidates.append(Pose(px,py,z,round(yaw),round(pitch)))
                if self.explore_no_gain and np.hypot(px-current.x,py-current.y)<=25:
                    # General targets include facades on any side of the street.
                    # Do not aim every candidate only at the ground ROI centroid.
                    for offset in (90,180,270):candidates.append(Pose(px,py,z,round((yaw+offset)%360),round(pitch)))
        return candidates

    def choose(self,coverage,current,elapsed):
        started=time.perf_counter(); options=[];exploration=[]
        stats=dict(generated=0,evaluated=0,alreadyObserved=0,outboundRejected=0,returnRejected=0,
                   budgetRejected=0,zeroGain=0,routeTimeouts=0,timeSliceExhausted=False,selected=None,stopReason=None)
        # Bound planning work as well as simulated flight time. A timed-out A* is not cached as impossible.
        deadline=started+max(.05,min(5.,self.cfg.budget-elapsed-self.cfg.reserve))
        candidates=self.candidates(coverage,current);stats['generated']=len(candidates)
        def route(a,b):
            before=self.path_timeouts
            result=self.path(a,b,min(deadline,time.perf_counter()+min(.8,.2*2**self.routing_effort)))
            stats['routeTimeouts']+=self.path_timeouts-before
            return result
        for pose in candidates:
            if time.perf_counter()>=deadline:stats['timeSliceExhausted']=True;break
            if self.view_key(pose) in self.attempted:stats['alreadyObserved']+=1;continue
            stats['evaluated']+=1
            path=route(current.position,pose.position)
            if not path:stats['outboundRejected']+=1;continue
            return_path=route(pose.position,self.home.position)
            if not return_path:stats['returnRejected']+=1;continue
            duration=self.travel_time(path)+self.turn_time(current,pose)+self.cfg.observe_seconds
            back=self.travel_time(return_path)*self.return_factor+self.turn_time(pose,self.home)
            if elapsed+(time.perf_counter()-started)+duration+back+self.cfg.reserve>self.cfg.budget:
                stats['budgetRejected']+=1;continue
            mask=self.visibility(pose); new=mask&~coverage.seen
            gain=float(new.sum()*self.world.resolution**2)
            option=dict(pose=pose,path=path,duration=duration,returnSeconds=back,gain=gain,score=gain/(duration+1),mask=mask,kind='coverage_view')
            if gain<=0:
                stats['zeroGain']+=1
                if self.explore_no_gain and np.linalg.norm(pose.position[:2]-current.position[:2])>=6:
                    # A new facade viewpoint can be useful even when predicted
                    # ground gain is zero. It earns no fictitious scanned area.
                    exploration.append({**option,'kind':'exploration_view','score':1/(duration+1)})
                continue
            options.append(option)
        if self.explore_no_gain:
            moving=[o for o in options if np.linalg.norm(o['pose'].position[:2]-current.position[:2])>=6]
            # Initial panorama and candidate confirmation already cover in-place
            # turns. When other reachable views exist, continue spatial search
            # instead of spending the budget on tiny yaw/height variations.
            if moving:options=moving
            elif exploration:options=exploration
        options.sort(key=lambda o:-o['score'])
        # Two-view beam lookahead: value a route into the far side even if its first view is modest.
        for option in options[:5]:
            if time.perf_counter()>=deadline: break
            best=option['score']
            for other in options[:10]:
                if time.perf_counter()>=deadline: break
                if other is option: continue
                path=self.path(option['pose'].position,other['pose'].position,deadline)
                duration=option['duration']+self.travel_time(path)+self.turn_time(option['pose'],other['pose'])+self.cfg.observe_seconds
                back=self.travel_time(self.path(other['pose'].position,self.home.position,deadline))*self.return_factor+self.turn_time(other['pose'],self.home)
                if elapsed+(time.perf_counter()-started)+duration+back+self.cfg.reserve>self.cfg.budget: continue
                gain=float(((option['mask']|other['mask'])&~coverage.seen).sum()*self.world.resolution**2)
                best=max(best,gain/(duration+1))
            option['score']=best
        # Planning itself used wall time. Retain cheaper feasible alternatives
        # instead of returning immediately when the first choice has just expired.
        now=elapsed+(time.perf_counter()-started)
        feasible=lambda o:now+o['duration']+o['returnSeconds']+self.cfg.reserve<=self.cfg.budget
        before=len(options);options=[o for o in options if feasible(o)];stats['budgetRejected']+=before-len(options)
        if not options:options=[o for o in exploration if feasible(o)]
        options.sort(key=lambda o:-o['score']); self.last_ms=(time.perf_counter()-started)*1000
        self.last_candidates=[dict(**o['pose'].public(),gain=round(o['gain'],1),seconds=round(o['duration'],2),kind=o['kind']) for o in options[:8]]
        if options:stats['selected']=options[0]['kind'];self.routing_effort=0
        elif stats['timeSliceExhausted'] or stats['routeTimeouts']:stats['stopReason']='planning_time_slice_exhausted'
        elif not candidates:stats['stopReason']='no_navigable_viewpoint'
        elif stats['budgetRejected']:stats['stopReason']='budget_reserved_for_return'
        elif stats['outboundRejected'] or stats['returnRejected']:stats['stopReason']='no_connected_viewpoint'
        else:stats['stopReason']='viewpoints_exhausted'
        self.last_diagnostics=stats
        return options[0] if options else None

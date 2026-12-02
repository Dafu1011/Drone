"""Measured obstacles in the next motion corridor; no target truth or coverage credit."""
import numpy as np
from .surface_coverage import depth_points
from .world import World


class ObservedObstacle(RuntimeError):
    def __init__(self,points):
        self.points=np.asarray(points,float)
        super().__init__('Real depth obstructs the next flight segment; replan required')


def corridor_obstacles(camera,pose,rotation,depth,start,end,clearance):
    points=depth_points(camera,pose,rotation,depth)
    start=np.asarray(start,float);end=np.asarray(end,float);delta=end-start
    length=float(np.linalg.norm(delta))
    if length<.75 or not len(points):return np.empty((0,3))
    along=(points-start)@delta/length
    nearest=start+np.clip(along,0,length)[:,None]*delta/length
    # A departure that moves away from an already-near obstacle is allowed.
    inside=(along>0)&(np.linalg.norm(points-start,axis=1)>1.)&(np.linalg.norm(points-nearest,axis=1)<clearance)
    hits=points[inside]
    if len(hits)<3:return np.empty((0,3))
    _,indices=np.unique(np.floor(hits/.25).astype(np.int64),axis=0,return_index=True)
    if len(indices)<3:return np.empty((0,3))
    return hits[indices]


def add_obstacles(planner,points):
    """Only raise navigation heights; never paint observations or lower a barrier."""
    if planner.navigation is None:
        w=planner.world
        planner.navigation=World(list(w.bounds),w.resolution,w.surface.copy(),w.ground.copy(),w.target.copy(),w.name,[],dict(w.metadata))
    nav=planner.navigation
    points=np.asarray(points,float).reshape(-1,3)
    ij=nav.index(points);inside=(ij[:,0]>=0)&(ij[:,0]<nav.w)&(ij[:,1]>=0)&(ij[:,1]<nav.h)
    ij=ij[inside];points=points[inside]
    if not len(points):return 0
    cells=ij[:,1]*nav.w+ij[:,0]
    known=np.isfinite(nav.surface.ravel()[cells]);cells=cells[known];points=points[known]
    np.maximum.at(nav.surface.ravel(),cells,points[:,2]+.5)
    nav._inflated.clear();planner.route_cache.clear()
    return int(len(np.unique(cells)))

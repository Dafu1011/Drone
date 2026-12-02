"""Conservative heightfield viewshed using supercover grid ray traversal.

Test each column at entry and exit height; unknown columns invalidate prediction.
This 2.5D model cannot certify bridges, overhangs or layered interiors.
"""
import numpy as np

def line_of_sight(world,origin,targets,clearance=1e-7):
    origin=np.asarray(origin,float); targets=np.asarray(targets,float)
    n=len(targets); blocked=np.zeros(n,bool); unknown=np.zeros(n,bool)
    if not n: return ~blocked,unknown
    delta=targets-origin; cell=np.broadcast_to(world.index(origin),(n,2)).copy()
    end=world.index(targets); step=np.sign(delta[:,:2]).astype(int)
    inv=np.full((n,2),np.inf)
    np.divide(world.resolution,np.abs(delta[:,:2]),out=inv,where=np.abs(delta[:,:2])>1e-12)
    boundary=np.array(world.bounds[:2])+(cell+(step>0))*world.resolution
    tmax=np.full((n,2),np.inf)
    np.divide(boundary-origin[:2],delta[:,:2],out=tmax,where=np.abs(delta[:,:2])>1e-12)
    entry=np.zeros(n); active=np.ones(n,bool)
    for _ in range(world.w+world.h+4):
        ids=np.flatnonzero(active)
        if not len(ids): break
        ix,iy=cell[ids].T; inside=(ix>=0)&(ix<world.w)&(iy>=0)&(iy<world.h)
        unknown[ids[~inside]]=True
        exit_t=np.minimum(np.min(tmax[ids],axis=1),1.)
        low=np.minimum(origin[2]+delta[ids,2]*entry[ids],origin[2]+delta[ids,2]*exit_t)
        z=np.full(len(ids),np.nan); z[inside]=world.surface[iy[inside],ix[inside]]
        unknown[ids[~np.isfinite(z)]]=True
        final=(cell[ids]==end[ids]).all(axis=1)
        blocked[ids]|=np.isfinite(z)&(z>=low-clearance)&~final
        blocked[ids]|=final&np.isfinite(z)&(z>targets[ids,2]+clearance)
        done=final|(exit_t>=1)|blocked[ids]|unknown[ids]; active[ids[done]]=False
        move=ids[~done]
        if len(move):
            next_t=np.min(tmax[move],axis=1); axes=tmax[move]<=next_t[:,None]+1e-12
            tie=move[axes.all(axis=1)]
            for axis in (0,1):
                if len(tie):
                    side=cell[tie].copy(); side[:,axis]+=step[tie,axis]
                    valid=(side[:,0]>=0)&(side[:,0]<world.w)&(side[:,1]>=0)&(side[:,1]<world.h)
                    sz=np.full(len(tie),np.nan); sz[valid]=world.surface[side[valid,1],side[valid,0]]
                    tz=origin[2]+delta[tie,2]*np.min(tmax[tie],axis=1)
                    unknown[tie]|=~np.isfinite(sz); blocked[tie]|=sz>=tz-clearance
            cell[move]+=axes*step[move]
            tmax[move]=np.where(axes,tmax[move]+inv[move],tmax[move]); entry[move]=next_t
            active[move]&=~(blocked[move]|unknown[move])
    unknown[active]=True
    return ~(blocked|unknown),unknown

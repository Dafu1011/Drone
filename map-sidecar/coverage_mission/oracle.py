"""Independent synthetic sensor: analytic ray/AABB intersection (no DSM traversal)."""
import numpy as np

def analytic_visibility(world,camera,pose):
    fov,quality,_,_,_=camera.project(world.points,pose)
    visible=fov&quality&world.target.ravel(); delta=world.points-pose.position
    for b in world.buildings:
        x,y,X,Y=b['bounds']; low=np.array([x,y,0.]); high=np.array([X,Y,b['height']])
        enter=np.full(len(delta),-np.inf); leave=np.full(len(delta),np.inf); possible=np.ones(len(delta),bool)
        for axis in range(3):
            parallel=np.abs(delta[:,axis])<1e-10
            possible&=~(parallel&((pose.position[axis]<low[axis])|(pose.position[axis]>high[axis])))
            a=np.full(len(delta),-np.inf); c=np.full(len(delta),np.inf)
            nonzero=~parallel
            a[nonzero]=(low[axis]-pose.position[axis])/delta[nonzero,axis]
            c[nonzero]=(high[axis]-pose.position[axis])/delta[nonzero,axis]
            enter=np.maximum(enter,np.minimum(a,c)); leave=np.minimum(leave,np.maximum(a,c))
        hit=possible&(leave>=enter)&(leave>1e-7)&(enter<1-1e-7)
        visible&=~hit
    return visible

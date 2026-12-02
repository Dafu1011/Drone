"""DepthPlanner pixels -> local ENU surface samples. No ground-plane assumption."""
import math
import numpy as np

def rotation(q):
    x,y,z,w=q
    norm=math.sqrt(x*x+y*y+z*z+w*w)
    if norm<1e-8: raise ValueError('Invalid quaternion')
    x,y,z,w=[v/norm for v in q]
    return np.array([[1-2*(y*y+z*z),2*(x*y-z*w),2*(x*z+y*w)],
                     [2*(x*y+z*w),1-2*(x*x+z*z),2*(y*z-x*w)],
                     [2*(x*z-y*w),2*(y*z+x*w),1-2*(x*x+y*y)]])

def project(depth, rgb, position, quaternion, fov, stride=8, max_range=500):
    h,w=depth.shape
    if not 1<fov<179: raise ValueError('Invalid FOV')
    if rgb.shape[:2]!=(h,w): raise ValueError('RGB/depth dimensions differ')
    yy,xx=np.mgrid[0:h:stride,0:w:stride]
    z=depth[yy,xx].astype(float)
    f=w/(2*math.tan(math.radians(fov)/2))
    # AirSim camera local axes are forward, right, down. DepthPlanner is forward-axis distance.
    local=np.stack([z,(xx-(w-1)/2)*z/f,(yy-(h-1)/2)*z/f],axis=-1)
    mask=np.isfinite(local).all(axis=-1)&(z>.1)&(np.linalg.norm(local,axis=-1)<max_range)
    ned=local[mask]@rotation(quaternion).T+np.asarray(position)
    enu=ned[:,[1,0,2]];enu[:,2]*=-1
    colors=rgb[yy,xx][mask,:3]
    return np.concatenate([np.round(enu,3),colors],axis=1).tolist()

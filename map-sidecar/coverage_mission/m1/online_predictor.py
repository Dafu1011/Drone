import numpy as np
from .visibility_engine import line_of_sight

def predict(world,camera,pose,world_to_camera=None):
    fov,quality,uv,depth,gsd=camera.project(world.points,pose,world_to_camera)
    target=world.target.ravel(); ids=np.flatnonzero(target&fov&quality&world.known.ravel())
    visible=np.zeros(len(target),bool); unknown=target&~world.known.ravel()
    los,uncertain=line_of_sight(world,pose.position,world.points[ids])
    visible[ids]=los; unknown[ids[uncertain]]=True
    blocked=np.zeros(len(target),bool); blocked[ids]=~los&~uncertain
    return dict(visible=visible,blocked=blocked,unknown=unknown,fov=fov&target,quality=quality,uv=uv,depth=depth,gsd=gsd)

def confirm_depth(prediction,depth_image,tolerance=.65):
    """Four real neighbouring DepthPlanner pixels must agree with ground axial depth."""
    result=np.zeros_like(prediction['visible']); ids=np.flatnonzero(prediction['visible'])
    if not len(ids): return result
    uv=prediction['uv'][ids]; x=np.floor(uv[:,0]).astype(int); y=np.floor(uv[:,1]).astype(int)
    h,w=depth_image.shape; valid=(x>=0)&(x<w-1)&(y>=0)&(y<h-1)
    ids,x,y=ids[valid],x[valid],y[valid]
    samples=np.stack([depth_image[y,x],depth_image[y+1,x],depth_image[y,x+1],depth_image[y+1,x+1]],axis=1)
    agree=np.isfinite(samples).all(axis=1)&(samples>.1).all(axis=1)&(np.abs(samples-prediction['depth'][ids,None])<=tolerance).all(axis=1)
    result[ids[agree]]=True
    return result

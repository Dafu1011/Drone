from dataclasses import dataclass
import math
import cv2
import numpy as np

@dataclass(frozen=True)
class Pose:
    x: float
    y: float
    z: float
    yaw: float = 90
    pitch: float = -40
    @property
    def position(self): return np.array([self.x,self.y,self.z],float)
    def public(self): return dict(x=self.x,y=self.y,z=self.z,yaw=self.yaw,pitch=self.pitch)

class Camera:
    def __init__(self,width=640,height=480,hfov=90,max_range=180,max_gsd=.6,min_incidence=.18,matrix=None,distortion=None):
        if width<2 or height<2 or not 1<hfov<179: raise ValueError('Invalid camera')
        self.width,self.height=width,height
        f=width/(2*math.tan(math.radians(hfov)/2))
        self.K=np.array(matrix if matrix is not None else [[f,0,(width-1)/2],[0,f,(height-1)/2],[0,0,1]],float)
        self.dist=np.asarray(distortion if distortion is not None else np.zeros(5),float)
        self.max_range,self.max_gsd,self.min_incidence=max_range,max_gsd,min_incidence

    def rotation(self,pose):
        yaw,pitch=np.radians([pose.yaw,pose.pitch])
        forward=np.array([np.sin(yaw)*np.cos(pitch),np.cos(yaw)*np.cos(pitch),np.sin(pitch)])
        right=np.array([np.cos(yaw),-np.sin(yaw),0.]); down=np.cross(forward,right)
        return np.stack([right,down,forward])

    def project(self,points,pose,world_to_camera=None):
        R=self.rotation(pose) if world_to_camera is None else world_to_camera
        relative=points-pose.position; local=relative@R.T; rvec,_=cv2.Rodrigues(R)
        uv,_=cv2.projectPoints(np.ascontiguousarray(points,dtype=float),rvec,-R@pose.position,self.K,self.dist)
        uv=uv.reshape(-1,2)
        fov=(local[:,2]>.1)&np.isfinite(uv).all(axis=1)&(uv[:,0]>=0)&(uv[:,0]<self.width-1)&(uv[:,1]>=0)&(uv[:,1]<self.height-1)
        distance=np.linalg.norm(relative,axis=1); incidence=np.maximum(0,pose.z-points[:,2])/np.maximum(distance,1e-9)
        gsd=distance/min(self.K[0,0],self.K[1,1])/np.maximum(incidence,.001)
        quality=(distance<=self.max_range)&(gsd<=self.max_gsd)&(incidence>=self.min_incidence)
        return fov,quality,uv,local[:,2],gsd

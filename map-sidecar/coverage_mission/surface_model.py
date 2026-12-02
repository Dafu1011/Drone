"""Height- and face-specific targets, NOT an XY coverage mask.

DSM exterior shell = a planning prior, never an observation. Lower surfaces
below raised tops remain unverified; a heightfield cannot establish whole-city
3D completeness or model arbitrary interiors, overhangs and vegetation gaps.
"""
import numpy as np
from .m1.visibility_engine import line_of_sight

NORMALS=np.array([[0,0,1],[-1,0,0],[1,0,0],[0,-1,0],[0,1,0],[0,0,1]],float)

class SurfaceModel:
    def __init__(self,world,dz=1.):
        self.world=world;self.dz=dz
        r=world.resolution;z=world.surface;valid=np.isfinite(z)
        cells=[np.flatnonzero(valid)];kinds=[np.zeros(valid.sum(),np.uint8)]
        heights=[z.ravel()[cells[0]]];spans=[np.zeros(valid.sum())]
        for kind,dy,dx in ((1,0,-1),(2,0,1),(3,-1,0),(4,1,0)):
            neighbour=np.full(z.shape,np.nan)
            ys=slice(max(0,-dy),min(world.h,world.h-dy));xs=slice(max(0,-dx),min(world.w,world.w-dx))
            neighbour[ys,xs]=z[slice(max(0,dy),min(world.h,world.h+dy)),slice(max(0,dx),min(world.w,world.w+dx))]
            ids=np.flatnonzero(valid&np.isfinite(neighbour)&(z-neighbour>.3))
            bottom=neighbour.ravel()[ids];delta=z.ravel()[ids]-bottom
            count=np.ceil(delta/dz).astype(int);repeated=np.repeat(np.arange(len(ids)),count)
            if not len(repeated):continue
            offset=np.arange(len(repeated))-np.repeat(np.cumsum(count)-count,count)
            size=delta[repeated]/count[repeated]
            cells.append(ids[repeated]);kinds.append(np.full(len(repeated),kind,np.uint8))
            heights.append(bottom[repeated]+(offset+.5)*size);spans.append(size)
        lower=np.flatnonzero(valid&np.isfinite(world.ground)&(z-world.ground>2.))
        cells.append(lower);kinds.append(np.full(len(lower),5,np.uint8))
        heights.append(world.ground.ravel()[lower]);spans.append(np.zeros(len(lower)))
        self.cells=np.concatenate(cells);self.kind=np.concatenate(kinds)
        self.height=np.concatenate(heights);self.span=np.concatenate(spans)
        self.normals=NORMALS[self.kind]
        self.points=world.points[self.cells].copy();self.points[:,2]=self.height
        self.points[:,0]+=self.normals[:,0]*r/2;self.points[:,1]+=self.normals[:,1]*r/2
        self.areas=np.where(self.span>0,self.span*r,r*r);self.reference=self.kind!=5;self.n=len(self.cells)
        # Groups bound prediction cost, keeping height and face normal separate.
        self.planning_xy=4.;self.planning_z=3.
        for attempt in range(6):
            bins=np.column_stack((np.floor((self.points[:,:2]-world.bounds[:2])/self.planning_xy),np.floor(self.points[:,2]/self.planning_z),self.kind)).astype(np.int32)
            _,first,self.groups=np.unique(bins,axis=0,return_index=True,return_inverse=True)
            if len(first)<=18000:break
            self.planning_xy*=1.5;self.planning_z*=1.5
        self.group_first=first

    def project(self,camera,pose,rotation=None,ids=None):
        ids=np.arange(self.n) if ids is None else np.asarray(ids)
        if not len(ids):return np.zeros(0,bool),np.zeros(0,bool),np.zeros((0,2)),np.zeros(0)
        p=self.points[ids];fov,_,uv,depth,_=camera.project(p,pose,rotation)
        delta=pose.position-p;distance=np.linalg.norm(delta,axis=1)
        incidence=np.einsum('ij,ij->i',delta,self.normals[ids])/np.maximum(distance,1e-9)
        gsd=distance/min(camera.K[0,0],camera.K[1,1])/np.maximum(incidence,.001)
        quality=(distance<=camera.max_range)&(incidence>=camera.min_incidence)&(gsd<=camera.max_gsd)
        return fov,quality,uv,depth

    def predict_groups(self,camera,pose):
        ids=self.group_first;fov,quality,_,_=self.project(camera,pose,ids=ids)
        selected=np.flatnonzero(fov&quality);visible=np.zeros(len(ids),bool)
        if len(selected):
            i=ids[selected]
            # Move outside the solid to prevent self-occlusion at a vertical face.
            los,_=line_of_sight(self.world,pose.position,self.points[i]+self.normals[i]*.03)
            visible[selected]=los
        return visible

    def confirm(self,camera,pose,rotation,depth,tolerance=.25):
        """Five subface points must each agree with four neighbouring pixels.

        Normals reject back sides. Actual depth, not DSM prediction, establishes
        visibility, permitting observations through real under-canopy gaps.
        """
        fov,quality,uv,axial=self.project(camera,pose,rotation)
        valid=np.isfinite(depth)&(depth>.1)&(depth<=camera.max_range)
        occluded=np.zeros(self.n,bool);confirmed=np.zeros(self.n,bool)
        ids=np.flatnonzero(fov);x=np.floor(uv[ids,0]).astype(int);y=np.floor(uv[ids,1]).astype(int)
        occluded[ids]=valid[y,x]&(depth[y,x]<axial[ids]-tolerance)
        ids=np.flatnonzero(fov&quality&~occluded);agree=np.ones(len(ids),bool)
        if not len(ids):return confirmed,occluded,fov&quality&~occluded
        p=self.points[ids];r=self.world.resolution;a=np.zeros_like(p);b=np.zeros_like(p)
        vertical=self.span[ids]>0;eastwest=np.isin(self.kind[ids],[1,2])
        a[:,0]=np.where(eastwest,0,r*.25);a[:,1]=np.where(eastwest,r*.25,0)
        b[:,1]=np.where(vertical,0,r*.25);b[:,2]=self.span[ids]*.25
        for sa,sb in ((0,0),(-1,-1),(-1,1),(1,-1),(1,1)):
            inside,_,pixels,d,_=camera.project(p+sa*a+sb*b,pose,rotation)
            x=np.clip(np.nan_to_num(pixels[:,0],nan=-1),0,camera.width-2).astype(int)
            y=np.clip(np.nan_to_num(pixels[:,1],nan=-1),0,camera.height-2).astype(int)
            sample=np.stack([depth[y,x],depth[y+1,x],depth[y,x+1],depth[y+1,x+1]],axis=1)
            agree &= inside&np.isfinite(sample).all(axis=1)&(sample>.1).all(axis=1)&(np.abs(sample-d[:,None])<=tolerance).all(axis=1)
        confirmed[ids[agree]]=True
        return confirmed,occluded,fov&quality&~occluded&~confirmed

    def public(self):
        # [XY cell, face kind, ENU height, vertical span]. No observed state here.
        # Kinds 0 top, 1 W, 2 E, 3 S, 4 N, 5 unverified lower.
        faces=np.column_stack((self.cells,self.kind,np.round(self.height,3),np.round(self.span,3))).ravel().tolist()
        return dict(version=2,faces=faces,stride=4,count=self.n,verticalResolution=self.dz,
                    geometrySource='DSM exterior shell + unverified lower surfaces',geometryComplete=False)

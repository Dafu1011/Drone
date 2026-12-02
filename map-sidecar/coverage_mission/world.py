from dataclasses import dataclass, field
import json
from pathlib import Path
import numpy as np
from scipy.ndimage import maximum_filter


def navigation_surface(world, obstacle_height_margin):
    """Add the execution height allowance to raised geometry on a private raster."""
    surface = world.surface.copy()
    raised = np.isfinite(surface) & np.isfinite(world.ground) & (surface - world.ground > 2.)
    surface[raised] += obstacle_height_margin
    return surface


@dataclass
class World:
    bounds: list
    resolution: float
    surface: np.ndarray  # rows increase northward, unlike atlas PNG/NPZ
    ground: np.ndarray
    target: np.ndarray
    name: str = 'world'
    buildings: list = field(default_factory=list)
    metadata: dict = field(default_factory=dict)

    def __post_init__(self):
        if not np.isfinite(self.bounds).all() or self.resolution <= 0:
            raise ValueError('Invalid map geometry')
        self.surface = np.asarray(self.surface, dtype=float)
        self.ground = np.asarray(self.ground, dtype=float)
        self.target = np.asarray(self.target, dtype=bool)
        if self.surface.shape != self.ground.shape or self.surface.shape != self.target.shape:
            raise ValueError('Map layers must share a grid')
        self.h, self.w = self.surface.shape
        if not np.allclose([self.bounds[0]+self.w*self.resolution,self.bounds[1]+self.h*self.resolution],self.bounds[2:]):
            raise ValueError('Bounds do not match raster dimensions')
        yy, xx = np.indices(self.surface.shape)
        self.points = np.column_stack((self.bounds[0]+(xx.ravel()+.5)*self.resolution,
                                      self.bounds[1]+(yy.ravel()+.5)*self.resolution,self.ground.ravel()))
        self.known = np.isfinite(self.surface) & np.isfinite(self.ground)
        self._inflated = {}

    def index(self, xy):
        return np.floor((np.asarray(xy)[..., :2]-self.bounds[:2])/self.resolution).astype(int)

    def sample(self, xy, inflated=0):
        ij = self.index(xy)
        good = (ij[..., 0]>=0)&(ij[..., 0]<self.w)&(ij[..., 1]>=0)&(ij[..., 1]<self.h)
        raster = self.surface
        if inflated:
            radius = int(np.ceil(inflated/self.resolution))
            if radius not in self._inflated:
                self._inflated[radius] = maximum_filter(np.nan_to_num(raster, nan=np.inf),size=2*radius+1, mode='constant', cval=np.inf)
            raster = self._inflated[radius]
        result = np.full(good.shape, np.nan)
        result[good] = raster[ij[..., 1][good], ij[..., 0][good]]
        return result

    def public(self):
        data=dict(name=self.name,bounds=self.bounds,resolution=self.resolution,width=self.w,height=self.h,
                    buildings=self.buildings,metadata=self.metadata,
                    surface=np.where(np.isfinite(self.surface),self.surface,-99999).ravel().tolist(),
                    target=self.target.astype(int).ravel().tolist(),known=self.known.astype(int).ravel().tolist())
        if hasattr(self,'surface_model'):data['surfaceModel']=self.surface_model.public()
        return data


def demo_world(kind='block', resolution=1):
    bounds = [0.,0.,120.,100.]
    h,w = int(100/resolution),int(120/resolution)
    surface=np.zeros((h,w)); ground=surface.copy(); target=np.ones((h,w),bool)
    boxes=[[48,34,72,66,26]] if kind=='single' else [[44,34,70,66,28],[16,64,34,84,16],[84,68,104,88,23],[82,14,102,34,18]]
    buildings=[]
    yy,xx=np.indices((h,w)); x=(xx+.5)*resolution; y=(yy+.5)*resolution
    for i,(x0,y0,x1,y1,z) in enumerate(boxes):
        mask=(x>=x0)&(x<x1)&(y>=y0)&(y<y1)
        surface[mask]=z; target[mask]=False
        buildings.append(dict(id=f'B{i+1}',bounds=[x0,y0,x1,y1],height=z))
    return World(bounds,resolution,surface,ground,target,'单栋建筑盲区' if kind=='single' else '街区覆盖测试',buildings,
                 dict(source='synthetic',groundVerified=True,coordinateSystem='ENU_METERS',scenario=kind))


def atlas_world(root,region='Scene1',resolution=2,ground_z=0,bounds=None):
    """Conservative height aggregation. Ground is an explicit flat-ground hypothesis.

    Unknown cells remain in the denominator; high surfaces are a provisional exclusion mask.
    """
    root=Path(root); manifest=json.loads((root/'data/atlas-current.json').read_text(encoding='utf-8-sig'))
    item=next((v for v in manifest['regions'] if v['id']==region),None)
    if item is None: raise ValueError('Unknown atlas region')
    if region.startswith('District'): raise ValueError('Select a Scene-sized ROI, not an entire district')
    if not .5<=resolution<=5 or not np.isfinite(ground_z): raise ValueError('Invalid grid/ground elevation')
    b=np.array(item['bounds'] if bounds is None else bounds,float)
    if b.shape!=(4,) or not np.isfinite(b).all() or np.any(b[2:]<=b[:2]):raise ValueError('Invalid ROI bounds')
    b[:2]=np.floor(b[:2]/resolution)*resolution; b[2:]=np.ceil(b[2:]/resolution)*resolution
    w,h=np.rint((b[2:]-b[:2])/resolution).astype(int)
    if w*h>150000: raise ValueError('ROI too large; use a coarser grid')
    surface=np.full((h,w),np.nan); folder=root/'data/atlases'/manifest['version']
    tiles=sorted([t for t in manifest['tiles'] if t.get('status')=='captured' and t['resolution']<=resolution
                  and t.get('kind')!='display-detail'],key=lambda t:-t['resolution'])
    for t in tiles:
        tb=t['bounds']; r=t['resolution']
        if tb[2]<=b[0] or tb[0]>=b[2] or tb[3]<=b[1] or tb[1]>=b[3]: continue
        path=folder/(t['id']+'-dsm.npz')
        if not path.exists(): continue
        with np.load(path) as data: source=data['elevation']
        c0=max(0,int(np.floor((b[0]-tb[0])/r))); c1=min(source.shape[1],int(np.ceil((b[2]-tb[0])/r)))
        r0=max(0,int(np.floor((tb[3]-b[3])/r))); r1=min(source.shape[0],int(np.ceil((tb[3]-b[1])/r)))
        if c1<=c0 or r1<=r0: continue
        sub=source[r0:r1,c0:c1]; yy,xx=np.indices(sub.shape)
        ix=np.floor((tb[0]+(xx+c0+.5)*r-b[0])/resolution).astype(int)
        iy=np.floor((tb[3]-(yy+r0+.5)*r-b[1])/resolution).astype(int)
        valid=(ix>=0)&(ix<w)&(iy>=0)&(iy<h)
        ids=(iy[valid]*w+ix[valid]).ravel(); vals=sub[valid].ravel()
        maxima=np.full(h*w,-np.inf); counts=np.zeros(h*w,int); known=np.zeros(h*w,int)
        np.add.at(counts,ids,1); np.add.at(known,ids,np.isfinite(vals))
        np.maximum.at(maxima,ids,np.nan_to_num(vals,nan=-np.inf))
        enough=(counts>0)&(known>=counts*.99)&(counts>=(resolution/r)**2*.9)
        surface.ravel()[enough]=np.maximum(np.nan_to_num(surface.ravel()[enough],nan=-np.inf),maxima[enough])
    ground=np.full((h,w),float(ground_z)); target=~(np.isfinite(surface)&(surface>ground_z+2))
    ground[np.isfinite(surface)&target]=surface[np.isfinite(surface)&target]
    return World(b.tolist(),resolution,surface,ground,target,region,[],dict(source='atlas',atlasVersion=manifest['version'],
        sceneId=manifest['sceneId'],fingerprint=manifest['fingerprint'],groundVerified=False,groundAssumption=ground_z,
        coordinateSystem='ENU_METERS',warning='平地高程假设与高度阈值分区；不是已验证的地面语义。未知格仍计入待扫面积。'))

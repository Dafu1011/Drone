"""Actual 3D observations: different heights and facade sides never merge."""
import numpy as np
from .world import World
from .coverage import Coverage
from .surface_model import SurfaceModel

DOMAIN='observed_3d_surfaces'

def depth_points(camera,pose,rotation,depth):
    depth=np.asarray(depth,float)
    if depth.shape!=(camera.height,camera.width):raise ValueError('Unaligned surface depth frame')
    yy,xx=np.indices(depth.shape)
    valid=np.isfinite(depth)&(depth>.1)&(depth<=camera.max_range)
    uv=np.stack([xx[valid],yy[valid],np.ones(int(valid.sum()))])
    local=np.linalg.solve(camera.K,uv)*depth[valid]
    keep=np.linalg.norm(local,axis=0)<=camera.max_range
    return pose.position+(rotation.T@local[:,keep]).T

class SurfaceCoverage:
    def __init__(self,world):
        metadata=dict(world.metadata,coverageDomain=DOMAIN,
                      coverageMeaning='Depth-confirmed 3D surface patches; roof/facade/lower layers independent')
        self.world=World(list(world.bounds),world.resolution,world.surface.copy(),world.ground.copy(),
                         np.ones_like(world.target),world.name,world.buildings,metadata)
        self.model=SurfaceModel(self.world);self.world.surface_model=self.model
        self.face_seen=np.zeros(self.model.n,bool);self.face_occluded=np.zeros(self.model.n,bool)
        # Persistent planning debt is separate from the latest-view yellow overlay.
        self.face_blind=np.zeros(self.model.n,bool)
        self.face_visible=np.zeros(self.model.n,bool);self.face_missing=np.zeros(self.model.n,np.uint16)
        self.coverage=Coverage(self.world)  # strict column summary, NOT planner reward
        self.voxels=set();self.voxel_resolution=.5;self.vertical_resolution=.5
        self.voxel_width=int(np.ceil((world.bounds[2]-world.bounds[0])/.5))
        self.voxel_height=int(np.ceil((world.bounds[3]-world.bounds[1])/.5))
        self.sensor_history=[];self.current_occluded=np.zeros(world.target.size,bool)
        self.sampled_columns=np.zeros(world.target.size,bool)
        self.missing=np.zeros(world.target.size,np.uint16)
        self.observed_area_samples=0.;self.repeated_area_samples=0.
        self.last_observation=None

    def observe(self,camera,pose,rotation,depth,elapsed,vehicle_pose):
        w=self.world;m=self.model;depth=np.asarray(depth,float)
        points=depth_points(camera,pose,rotation,depth)
        inside=(points[:,0]>=w.bounds[0])&(points[:,0]<w.bounds[2])&(points[:,1]>=w.bounds[1])&(points[:,1]<w.bounds[3])
        points=points[inside];new_voxels=[];current_columns=np.zeros(w.target.size,bool)
        if len(points):
            columns=w.index(points);current_columns[columns[:,1]*w.w+columns[:,0]]=True
            self.sampled_columns|=current_columns
            ij=np.floor((points[:,:2]-w.bounds[:2])/self.voxel_resolution).astype(np.int64)
            keys=np.floor(points[:,2]/self.vertical_resolution).astype(np.int64)*(self.voxel_width*self.voxel_height)+ij[:,1]*self.voxel_width+ij[:,0]
            new_voxels=sorted(set(map(int,np.unique(keys)))-self.voxels);self.voxels.update(new_voxels)
        confirmed,occluded,mismatch=m.confirm(camera,pose,rotation,depth)
        self.observed_area_samples+=float(m.areas[confirmed&m.reference].sum())
        self.repeated_area_samples+=float(m.areas[confirmed&self.face_seen&m.reference].sum())
        new=confirmed&~self.face_seen;self.face_seen|=confirmed
        self.face_blind |= occluded&~self.face_seen
        self.face_blind[self.face_seen]=False
        self.face_occluded=occluded;self.face_visible=confirmed
        self.face_missing[mismatch]=np.minimum(self.face_missing[mismatch].astype(np.uint32)+1,65535)
        self.face_missing[confirmed]=0
        # Full green only when ALL represented heights / sides / lower layers
        # have evidence. A partially observed column uses state 5.
        remaining=np.bincount(m.cells,weights=~self.face_seen,minlength=w.target.size)
        count=np.bincount(m.cells,minlength=w.target.size)
        complete=(remaining==0)&(count>0)
        self.current_occluded=np.bincount(m.cells,weights=occluded,minlength=w.target.size)>0
        current_columns|=np.bincount(m.cells,weights=confirmed,minlength=w.target.size)>0
        prediction=dict(visible=current_columns,blocked=self.current_occluded,unknown=count==0)
        self.coverage.observe(prediction,complete,elapsed,vehicle_pose)
        record=dict(t=round(elapsed,3),validSurfacePixels=len(points),newFaces=int(new.sum()),
                    newReferenceArea=float(m.areas[new&m.reference].sum()),
                    newFacadeArea=float(m.areas[new&(m.kind>0)&(m.kind<5)].sum()),
                    newSurfaceVoxels=len(new_voxels),
                    observedFaces=int(confirmed.sum()),occludedFaces=int(occluded.sum()),surfaceVoxels=len(self.voxels),
                    camera=pose.public(),width=camera.width,height=camera.height)
        self.last_observation=record
        self.sensor_history.append(record)
        self.coverage.events[-1].update(faceNew=np.flatnonzero(new).tolist(),faceVisible=np.flatnonzero(confirmed).tolist(),
            faceOccluded=np.flatnonzero(occluded).tolist(),voxelNew=new_voxels,surfaceVoxels=len(self.voxels))
        self.coverage.history[-1]['area']=round(float(m.areas[self.face_seen&m.reference].sum()),3)
        return int(new.sum())+len(new_voxels)

    def planning_weights(self):
        m=self.model;weight=m.areas*~self.face_seen
        # Lower hypotheses attract exploration but are not certified geometry.
        weight=np.where(m.reference,weight,weight*.35)
        n=len(m.group_first)
        return tuple(np.bincount(m.groups,weights=x,minlength=n) for x in
                     (weight,weight*(self.face_blind|self.face_occluded),weight/(1+.2*self.face_missing)))

    def reference_weights(self):
        m=self.model
        return np.bincount(m.groups,weights=m.areas*((~self.face_seen)&m.reference),
                           minlength=len(m.group_first))

    def lower_unseen(self):
        """Observed upper surface over an unconfirmed lower hypothesis.

        This is a display distinction, not free space, verified ground or new
        coverage. Only depth-confirmed kind-0 faces establish an observed top;
        a raw XY depth hit, a wall or the prebuilt height map is insufficient.
        Deriving it from face_seen also makes historical replay deterministic.
        """
        m=self.model
        upper_seen=np.zeros(self.world.target.size,bool)
        upper_seen[m.cells[self.face_seen&(m.kind==0)]]=True
        lower=(m.kind==5)&~self.face_seen&upper_seen[m.cells]
        columns=np.zeros(self.world.target.size,bool)
        columns[m.cells[lower]]=True
        return lower,columns

    def states(self):
        m=self.model;n=self.world.target.size
        totals=np.bincount(m.cells,minlength=n);seen=np.bincount(m.cells,weights=self.face_seen,minlength=n)
        result=np.ones(n,np.uint8);result[totals==0]=4;result[self.current_occluded]=3
        result[(seen>0)|self.sampled_columns]=5;result[(seen==totals)&(totals>0)]=2
        # Blue is more specific than partial-known purple or current yellow:
        # an observed top still leaves the represented lower layer unverified.
        # It cannot overlap a fully observed (green) column.
        _,underlayer_columns=self.lower_unseen();result[underlayer_columns]=6
        return result.tolist()

    def public(self,full=False):
        m=self.model;reference=m.reference;area=float(m.areas[reference].sum())
        covered=float(m.areas[reference&self.face_seen].sum());metrics=self.coverage.metrics()
        metrics.update(targetArea=round(area,3),coveredArea=round(covered,3),remainingArea=round(area-covered,3),
            coverage=covered/max(1,area),coverageDomain=DOMAIN,surfaceVoxels=len(self.voxels),
            largestUnseenArea=None,predictionFalsePositiveRate=None,geometryComplete=False,wholeSceneKnownFraction=None,
            repeatRatio=self.repeated_area_samples/max(1,self.observed_area_samples),repeatDomain='reference_3d_surface_area',
            roofGroundArea=round(float(m.areas[(m.kind==0)&self.face_seen].sum()),3),
            facadeArea=round(float(m.areas[(m.kind>0)&(m.kind<5)&self.face_seen].sum()),3),
            unverifiedLowerArea=round(float(m.areas[(m.kind==5)&~self.face_seen].sum()),3),
            pendingBlindArea=round(float(m.areas[m.reference&~self.face_seen&(self.face_blind|self.face_occluded)].sum()),3),
            areaMeaning='Depth-confirmed sampled exterior surface area including vertical facades; incomplete geometry, NOT whole-scene completeness')
        lower_unseen,underlayer_columns=self.lower_unseen()
        surface=dict(version=2,domain=DOMAIN,verticalResolution=self.vertical_resolution,voxelResolution=self.voxel_resolution,
            voxelWidth=self.voxel_width,voxelHeight=self.voxel_height,surfaceVoxels=len(self.voxels),
            voxelKeys=sorted(self.voxels),seenFaces=np.flatnonzero(self.face_seen).tolist(),
            visibleFaces=np.flatnonzero(self.face_visible).tolist(),occludedFaces=np.flatnonzero(self.face_occluded).tolist(),
            lowerUnseenFaces=np.flatnonzero(lower_unseen).tolist(),
            underlayerColumns=np.flatnonzero(underlayer_columns).tolist(),
            underlayerMeaning='Observed top with an unconfirmed lower hypothesis at the same XY; not verified ground, free space or added coverage.',
            geometryComplete=False)
        result=dict(metrics=metrics,states=self.states(),visible=[],currentOccluded=np.flatnonzero(self.current_occluded).tolist(),
                    history=self.coverage.history,surfaceCoverage=surface)
        if full:result.update(events=self.coverage.events,firstSeen=self.coverage.first_seen.tolist(),
                              lastSeen=self.coverage.last_seen.tolist(),sampleCounts=self.coverage.count.tolist(),sensorFrames=self.sensor_history)
        return result

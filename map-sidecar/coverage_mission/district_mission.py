"""District-wide 3D evidence with conservative local navigation.

The coarse district shell is only a planning prior; actual depth voxels retain
0.5 m XYZ resolution. It cannot certify a whole-city 3D completeness percentage.
"""
from dataclasses import replace
import numpy as np
from .district import BOUNDS,CAL_RES
from .mission import Mission
from .surface_coverage import SurfaceCoverage
from .blind_planner import BlindPlanner

class DistrictMission(Mission):
    def __init__(self,atlas,config,strategy='dynamic',home=None,adapter=None):
        self.atlas=atlas
        source=atlas.world(resolution=10)
        super().__init__(source,config,strategy,home,adapter)
        self.surface_coverage=SurfaceCoverage(source)
        self.planner=BlindPlanner(self.world,self.camera,self.config,self.home,self.surface_coverage)
        if adapter and adapter.control:self.planner.return_factor=2.
        if adapter:
            self.planner.cfg.spacing=35
            self.refresh_navigation()

    def refresh_navigation(self):
        p=self.pose.position;h=self.home.position
        bounds=[max(BOUNDS[0],min(p[0],h[0])-140),max(BOUNDS[1],min(p[1],h[1])-140),
                min(BOUNDS[2],max(p[0],h[0])+140),min(BOUNDS[3],max(p[1],h[1])+140)]
        resolution=max(1,int(np.ceil(np.sqrt((bounds[2]-bounds[0])*(bounds[3]-bounds[1])/160000))))
        nav=self.atlas.world(bounds,resolution=resolution)
        nav.surface[nav.calibration_labels!=1]=np.inf
        self.planner.navigation=nav;self.planner.route_cache.clear()
        self.navigation_center=p.copy()

    def observe(self):
        if self.adapter is None:return
        pose,camera,R,depth,stamp=self.adapter.capture()
        if stamp==getattr(self,'last_stamp',None):return
        self.last_stamp=stamp;self.camera_pose=pose;self.camera=camera;self.planner.camera=camera
        self.pose=replace(self.adapter.vehicle_pose(),pitch=pose.pitch);self._clock()
        if np.linalg.norm(self.pose.position[:2]-self.navigation_center[:2])>50:self.refresh_navigation()
        new=self.surface_coverage.observe(camera,pose,R,depth,self.elapsed,self.pose)
        self.planner.observed(self.pose,new)
        self.trail.append([self.pose.x,self.pose.y,self.pose.z,round(self.elapsed,3),self.pose.yaw,self.pose.pitch])

    def planning_coverage(self):return self.surface_coverage.coverage

    def public(self,full=False):
        data=super().public(full)
        data['calibration']=dict(groundArea=self.atlas.meta['groundArea'],unknownArea=self.atlas.meta['unknownArea'],
            status=self.atlas.meta['status'],resolution=CAL_RES,groundVerified=False)
        data['metrics']['referenceGeometryResolution']=self.world.resolution
        return data

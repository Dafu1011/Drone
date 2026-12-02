"""Actual depth observations and continuous multirotor movement; never teleport."""
import time
import math
import json
from dataclasses import replace
from pathlib import Path
import uuid
import threading
import numpy as np
from .m1.camera_fov import Camera,Pose


LANDING_SEARCH_RADIUS = 6.


def _close_rpc(client):
    transport = getattr(client, 'client', None)
    if transport is not None:
        transport.close()


class HeadingTimeout(RuntimeError):
    """Position and collision checks passed, but body yaw still differs from the setpoint."""

    def __init__(self, requested, actual):
        self.remaining = abs((actual-requested+180)%360-180)
        super().__init__(f'Vehicle heading was not reached: requested {requested:.1f}°, measured {actual:.1f}°')


class AirSimAdapter:
    active_controller=None
    _acquisition_lock = threading.Lock()
    def __init__(self,world,port=41451,vehicle='',camera='0',control=False):
        import fast_rpc  # project-local decoder compatibility
        import airsim
        from scene_identity import verify_scene_identity
        self.airsim=airsim; self.control=False; self.vehicle=vehicle; self.camera_name=camera;self.world=world
        self.client=airsim.MultirotorClient(ip='127.0.0.1',port=port,timeout_value=6)
        try:
            if not self.client.ping(): raise RuntimeError('AirSim is not connected')
            if world.metadata.get('source')!='atlas': raise ValueError('Live adapter requires an atlas ROI')
            self.identity_report=verify_scene_identity(self.client,world.metadata.get('fingerprint'))
        except Exception:
            _close_rpc(self.client)
            raise
        self.previous_camera=None; self.stopped=False
        self.lease_path=Path(__file__).resolve().parents[1]/'coverage_runs/district01-live/control-lease.json'
        # Reading collision info clears its event edge in this AirSim build.
        # Only the controller may establish a collision baseline.
        self.collision_stamp=0
        self.control_acquisition_pending=False
        self.port=port;self.latest_rgb=None;self.rpc_thread=threading.get_ident()
        self.control_error=None;self.motion_trace=[];self.control_stop=threading.Event();self.control_worker=None
        self.initial_collision_stamp=int(self.collision_stamp);self.flight_collision=None
        self.startup_report=None;self.scene_setup_report=None;self.ground_contact_anchor=None
        self.landing_planner=None;self.landing_diagnostics=[];self.landing_recovery=[]
        self.depth_guard_enabled=False;self.depth_guard_clearance=3.
        if control:self.start_control()

    def _start_control_worker(self,target):
        previous=AirSimAdapter.active_controller
        if (previous is not None and previous is not self and
                (previous.control or getattr(previous, 'control_acquisition_pending', False))):
            raise RuntimeError('Another in-process flight controller is active')
        self.target=target;self.command_speed=2.;self.control_error=None;self.control_stop.clear()
        self.control_worker=threading.Thread(target=self._control_loop,daemon=True);self.control_worker.start()
        AirSimAdapter.active_controller=self

    def _api_control_enabled(self):
        enabled = self.client.isApiControlEnabled(vehicle_name=self.vehicle)
        if type(enabled) is not bool:
            raise RuntimeError('AirSim API control readback was inconclusive')
        return enabled

    def reconcile_control_acquisition(self):
        """Resolve a lost enable readback for cleanup only, without resuming startup."""
        if not self.control_acquisition_pending:
            return self.control
        self._on_thread()
        if not self._api_control_enabled():
            self.control_acquisition_pending = False
            return False
        state = self.client.getMultirotorState(vehicle_name=self.vehicle)
        if state.landed_state == self.airsim.LandedState.Landed:
            self._prepare_ground_cleanup()
        elif state.landed_state == self.airsim.LandedState.Flying:
            self._start_control_worker(self.vehicle_pose())
        else:
            raise RuntimeError('Cannot reconcile control with unrecognized aircraft state')
        self.control = True
        self.control_acquisition_pending = False
        return True

    def _prepare_ground_cleanup(self):
        self._landing_cleanup = dict(landingGround=None, groundMeasurement=None,
                                     disarmed=False, releaseRequested=False)
        self.landing_descent = []

    def start_control(self,planner=None,takeoff_height=None,progress=None):
        if not self._acquisition_lock.acquire(blocking=False):
            raise RuntimeError('Another flight controller is acquiring API control')
        try:
            return self._start_control(planner, takeoff_height, progress)
        finally:
            self._acquisition_lock.release()

    def _start_control(self,planner=None,takeoff_height=None,progress=None):
        """Claim control, optionally taking off in place before the mission clock.

        Existing callers keep the airborne-only default. The search CLI supplies
        its calibrated navigation/planner and an explicit takeoff height.
        """
        if self.control:raise RuntimeError('This adapter already controls the vehicle')
        if getattr(self, 'control_acquisition_pending', False):
            raise RuntimeError('Resolve the pending API control readback before another start')
        # Exploration holds an atomic local lease before claiming AirSim. Old
        # search/coverage entry points must not race or replace that controller.
        # A matching in-memory token identifies only the adapter that acquired
        # this lease; a leftover file is never an invitation to steal control.
        from .exploration_live import CONTROLLER_LOCK
        if CONTROLLER_LOCK.exists():
            lease=json.loads(CONTROLLER_LOCK.read_text(encoding='utf-8'))
            token=lease.get('token')
            if not token or token!=getattr(self,'exploration_controller_token',None):
                raise RuntimeError('Another exploration session owns the local controller lease')
        self.landing_planner=planner
        self._on_thread();a=self.airsim;vehicle=self.vehicle
        previous = AirSimAdapter.active_controller
        if previous is not None and previous is not self:
            if getattr(previous, 'control_acquisition_pending', False) or (previous.control and
                    not (previous.stopped and previous.port == self.port and previous.vehicle == vehicle
                         and previous.lease_path == self.lease_path)):
                raise RuntimeError('Another in-process flight controller is active')
        handoff = None
        already_enabled = self._api_control_enabled()
        if already_enabled:
            handoff = json.loads(self.lease_path.read_text()) if self.lease_path.exists() else {}
            age = time.time() - handoff.get('created', 0)
            if (getattr(self, 'exploration_controller_token', None) or handoff.get('consumed') is not False
                    or handoff.get('vehicle') != vehicle or handoff.get('port') != self.port
                    or not 0 <= age <= 900):
                raise RuntimeError('Another task may own API control; no valid local handoff lease')
        elif previous is not None and previous is not self and previous.control:
            raise RuntimeError('Previous controller has not confirmed its release')
        started=time.monotonic();state=self.client.getMultirotorState(vehicle_name=vehicle)
        landed=state.landed_state==a.LandedState.Landed;current=self.vehicle_pose()
        target=current;ground=None
        if landed:
            if takeoff_height is None or planner is None:
                raise RuntimeError('Start an airborne vehicle inside the selected ROI before autonomous coverage')
            from .flight_start import takeoff_target,ground_contact_anchor
            collision=self.client.simGetCollisionInfo(vehicle_name=vehicle)
            self.collision_stamp=int(collision.time_stamp)
            self.ground_contact_anchor=ground_contact_anchor(planner,current,collision)
            target,ground=takeoff_target(planner,current,takeoff_height,self.ground_contact_anchor)
        elif state.landed_state!=a.LandedState.Flying:
            raise RuntimeError('Unrecognized vehicle flight state')
        elif planner and not planner.safe_segment(current.position,current.position):
            raise RuntimeError('Airborne start violates ROI, clearance or mission altitude limits')
        # Validate geometry and controller ownership BEFORE enabling or arming.
        self.previous_camera=self.client.simGetCameraInfo(self.camera_name,vehicle_name=vehicle).pose
        if self._api_control_enabled() != already_enabled:
            raise RuntimeError('API control changed during preflight')
        if handoff is not None:
            # The only authorized local takeover is a parked hover explicitly
            # offered by close(). A running mission is never interrupted.
            handoff['consumed'] = True
            self.lease_path.write_text(json.dumps(handoff))
            if previous is not None and previous is not self and previous.control:
                previous.control_stop.set()
                if previous.control_worker:
                    previous.control_worker.join(timeout=2)
                    if previous.control_worker.is_alive():
                        previous.control_stop.clear()
                        handoff['consumed'] = False
                        self.lease_path.write_text(json.dumps(handoff))
                        raise RuntimeError('Previous hover worker did not stop for handoff')
                previous.control = False
        else:
            AirSimAdapter.active_controller = self
            self.control_acquisition_pending = True
            try:
                self.client.enableApiControl(True,vehicle_name=vehicle)
            except Exception:
                # The command may have reached AirSim despite a lost response.
                # The independent readback below decides whether it took effect.
                pass
            try:
                acquired = self._api_control_enabled()
            except Exception as exc:
                raise RuntimeError('API control acquisition is unconfirmed; no flight command issued') from exc
            self.control_acquisition_pending = False
            if not acquired:
                raise RuntimeError('AirSim did not grant API control; no flight command issued')
        AirSimAdapter.active_controller = self
        self.control=True;self.stopped=False
        try:
            if not landed:
                self.collision_stamp = int(self.client.simGetCollisionInfo(vehicle_name=vehicle).time_stamp)
            if landed:
                if progress:progress('Takeoff: arm -> lift off -> %.1f m above calibrated ground (ENU height %.2f m).'%(takeoff_height,target.z))
                if not self.client.armDisarm(True,vehicle_name=vehicle):raise RuntimeError('AirSim refused to arm the vehicle')
                # RPC timeout exceeds the asynchronous takeoff timeout.
                self._replace_rpc_client(35)
                self.client.takeoffAsync(timeout_sec=20,vehicle_name=vehicle).join()
                lifted=self.vehicle_pose();flight=self.client.getMultirotorState(vehicle_name=vehicle)
                if flight.landed_state!=a.LandedState.Flying or lifted.z<ground+1:
                    raise RuntimeError('Takeoff was not confirmed by flight state and measured altitude')
                if np.linalg.norm(lifted.position[:2]-current.position[:2])>1.25:
                    raise RuntimeError('Vehicle drifted outside the validated vertical takeoff corridor')
                collision=self.client.simGetCollisionInfo(vehicle_name=vehicle)
                if collision.has_collided and collision.time_stamp>self.collision_stamp:
                    # Ground contact at lift-off is setup evidence, not a flight
                    # obstacle. A new side/overhead collision remains an error.
                    floor_contact=collision.normal.z_val<-.7 and abs(-collision.position.z_val-ground)<1.
                    if not floor_contact:raise RuntimeError('Obstacle collision during takeoff')
                self.collision_stamp=collision.time_stamp
                self._start_control_worker(lifted)
                duration=abs(target.z-lifted.z)/2.
                self.move(target,duration,max(20.,duration*2+10.))
                settle_deadline=time.monotonic()+10;stable_since=None
                while time.monotonic()<settle_deadline:
                    if self.control_error:raise RuntimeError(self.control_error)
                    pose=self.vehicle_pose();s=self.client.getMultirotorState(vehicle_name=vehicle);v=s.kinematics_estimated.linear_velocity
                    stable=np.linalg.norm(pose.position-target.position)<.4 and np.linalg.norm([v.x_val,v.y_val,v.z_val])<.5 and s.landed_state==a.LandedState.Flying
                    if stable:
                        if stable_since is None:stable_since=time.monotonic()
                        if time.monotonic()-stable_since>=.5:break
                    else:stable_since=None
                    time.sleep(.1)
                else:raise RuntimeError('Takeoff height did not stabilize')
                if not planner.safe_segment(pose.position,pose.position):raise RuntimeError('Measured takeoff pose is not safe for the mission')
                self.hold()
            else:self._start_control_worker(current)
            pose=self.vehicle_pose()
            self.startup_report=dict(autoTakeoff=landed,startENU=current.position.tolist(),readyENU=pose.position.tolist(),
                ground=ground,takeoffHeight=takeoff_height if landed else None,wallSeconds=round(time.monotonic()-started,3),
                excludedFromSearchBudget=True,teleportUsed=False,trajectory=list(self.motion_trace),
                groundContactCalibration=getattr(self,'ground_contact_anchor',None))
            self.motion_trace.clear();self.initial_collision_stamp=int(self.collision_stamp)
            self._replace_rpc_client(15)
            if progress:progress('Airborne ready. Search timer starts now; takeoff is recorded separately.')
            return pose
        except BaseException:
            # A failed setup must not release an airborne vehicle's API control.
            # Leave a live hover for the caller's finally/landing path.
            if self.control and not (self.control_worker and self.control_worker.is_alive()):
                try:
                    s=self.client.getMultirotorState(vehicle_name=vehicle)
                    if s.landed_state==a.LandedState.Landed:
                        self._prepare_ground_cleanup()
                        self._finish_landing_cleanup()
                    elif s.landed_state==a.LandedState.Flying:
                        self._start_control_worker(self.vehicle_pose())
                except Exception:pass
            raise

    def _control_loop(self):
        # SimpleFlight needs a continuous setpoint during slow image/geometry computation.
        c = None
        try:
            c=self.airsim.MultirotorClient(ip='127.0.0.1',port=self.port,timeout_value=10)
            while not self.control_stop.is_set():
                s=c.getMultirotorState(vehicle_name=self.vehicle);p=s.kinematics_estimated.position
                position=np.array([p.y_val,p.x_val,-p.z_val]);target=self.target
                delta=target.position[:2]-position[:2];distance=np.linalg.norm(delta)
                velocity=delta*min(1.,self.command_speed/max(distance,1e-6)) if distance>getattr(self,'position_deadband',.25) else np.zeros(2)
                down_velocity=float(np.clip((position[2]-target.z)*1.5,-3.,3.))
                if not self.stopped:self.motion_trace.append([float(position[0]),float(position[1]),float(position[2]),int(s.timestamp),time.time(),target.x,target.y,target.z,float(velocity[1]),float(velocity[0]),target.yaw,down_velocity])
                # Refresh before the previous command expires. Waiting for each
                # short command to finish leaves a no-setpoint gap in this build.
                c.moveByVelocityAsync(float(velocity[1]),float(velocity[0]),down_velocity,1.,
                    drivetrain=self.airsim.DrivetrainType.MaxDegreeOfFreedom,yaw_mode=self.airsim.YawMode(False,target.yaw),vehicle_name=self.vehicle)
                self.control_stop.wait(.1)
        except Exception as exc:self.control_error=str(exc)
        finally:
            _close_rpc(c)

    def _replace_rpc_client(self, timeout):
        previous = self.client
        self.client = self.airsim.MultirotorClient(ip='127.0.0.1', port=self.port, timeout_value=timeout)
        self.rpc_thread = threading.get_ident()
        if self.client is not previous:
            _close_rpc(previous)

    def _on_thread(self):
        if self.rpc_thread!=threading.get_ident():
            self._replace_rpc_client(15)

    def vehicle_pose(self):
        self._on_thread()
        state=self.client.getMultirotorState(vehicle_name=self.vehicle)
        self.last_pose_landed = state.landed_state == self.airsim.LandedState.Landed
        p=state.kinematics_estimated.position; q=state.kinematics_estimated.orientation
        yaw=math.degrees(math.atan2(2*(q.w_val*q.z_val+q.x_val*q.y_val),1-2*(q.y_val*q.y_val+q.z_val*q.z_val)))%360
        return Pose(p.y_val,p.x_val,-p.z_val,yaw,-45)

    def capture(self):
        self._on_thread()
        from mapping import rotation
        a=self.airsim
        rgb,frame=self.client.simGetImages([a.ImageRequest(self.camera_name,a.ImageType.Scene,False,True),a.ImageRequest(self.camera_name,a.ImageType.DepthPlanar,True,False)],vehicle_name=self.vehicle)
        self.latest_rgb=bytes(rgb.image_data_uint8)
        self.latest_rgb_shape=(rgb.width,rgb.height);self.latest_rgb_stamp=int(rgb.time_stamp)
        if frame.width<2 or frame.height<2: raise RuntimeError('Empty live depth frame')
        info=self.client.simGetCameraInfo(self.camera_name,vehicle_name=self.vehicle)
        p,q=frame.camera_position,frame.camera_orientation
        Rned=rotation([q.x_val,q.y_val,q.z_val,q.w_val])
        enu_to_ned=np.array([[0,1,0],[1,0,0],[0,0,-1.]])
        local_to_cv=np.array([[0,1,0],[0,0,1],[1,0,0.]])
        R=local_to_cv@Rned.T@enu_to_ned
        forward=R[2]
        if np.hypot(forward[0],forward[1]) < math.sin(math.radians(3)):
            # At nadir/zenith the optical axis has no stable azimuth. Image
            # right still records how the frame is oriented on the ground.
            right=R[0]
            yaw=float(np.degrees(np.arctan2(-right[1],right[0]))%360)
        else:
            yaw=float(np.degrees(np.arctan2(forward[0],forward[1]))%360)
        pitch=float(np.degrees(np.arcsin(np.clip(forward[2],-1,1))))
        pose=Pose(p.y_val,p.x_val,-p.z_val,yaw,pitch)
        camera=Camera(frame.width,frame.height,float(info.fov))
        depth=np.array(frame.image_data_float,dtype=float).reshape(frame.height,frame.width)
        return pose,camera,R,depth,int(frame.time_stamp)

    def _check_motion_depth(self,current,target):
        from .route_guard import corridor_obstacles,ObservedObstacle
        delta=target.position-current.position
        # Sub-metre final settling and attitude-only observations are not new
        # travel corridors; aiming at that tiny error can image the aircraft.
        if np.linalg.norm(delta)<.75:return
        yaw=math.degrees(math.atan2(delta[0],delta[1])) if np.linalg.norm(delta[:2])>.1 else current.yaw
        pitch=math.degrees(math.atan2(delta[2],max(.001,np.linalg.norm(delta[:2]))))
        a=self.airsim
        self.client.simSetCameraPose(self.camera_name,a.Pose(a.Vector3r(),a.to_quaternion(
            math.radians(np.clip(pitch,-85,85)),0,math.radians((yaw-current.yaw+180)%360-180))),vehicle_name=self.vehicle)
        try:
            self.capture()  # discard a possibly queued old render
            pose,camera,R,depth,_=self.capture()
            direction=delta/np.linalg.norm(delta)
            if float(R[2]@direction)<.9:raise RuntimeError('Motion depth camera failed to face the flight direction')
            if (np.isfinite(depth)&(depth>.1)).sum()<depth.size*.2:raise RuntimeError('Insufficient live depth for flight corridor check')
            hits=corridor_obstacles(camera,pose,R,depth,current.position,target.position,self.depth_guard_clearance)
            if len(hits):
                self.hold()
                raise ObservedObstacle(hits)
        finally:
            self.client.simSetCameraPose(self.camera_name,a.Pose(a.Vector3r(),a.to_quaternion(
                math.radians(target.pitch),0,0)),vehicle_name=self.vehicle)

    def move(self,target,duration,timeout):
        self._on_thread()
        if not self.control or self.stopped: raise RuntimeError('Live flight controller is not active')
        a=self.airsim
        if getattr(self,'depth_guard_enabled',False):self._check_motion_depth(self.vehicle_pose(),target)
        # Relative gimbal yaw=0; multirotor body yaw supplies requested heading.
        self.client.simSetCameraPose(self.camera_name,a.Pose(a.Vector3r(),a.to_quaternion(math.radians(target.pitch),0,0)),vehicle_name=self.vehicle)
        current=self.vehicle_pose();distance=float(np.linalg.norm(current.position-target.position))
        self.command_speed=min(3.,max(1.,distance/max(duration,.1)));self.target=target
        deadline=time.monotonic()+max(.1,timeout)
        while time.monotonic()<deadline:
            if self.control_error:raise RuntimeError('Flight setpoint loop failed: '+self.control_error)
            actual=self.vehicle_pose()
            if np.linalg.norm(actual.position[:2]-target.position[:2])<1.25 and abs(actual.z-target.z)<1. and abs((actual.yaw-target.yaw+180)%360-180)<6:break
            time.sleep(.15)
        collision=self.client.simGetCollisionInfo(vehicle_name=self.vehicle)
        if collision.has_collided and collision.time_stamp>self.collision_stamp:
            self.flight_collision=dict(timestamp=int(collision.time_stamp),object=collision.object_name,
                positionENU=[collision.position.y_val,collision.position.x_val,-collision.position.z_val])
            raise RuntimeError('AirSim collision detected')
        actual=self.vehicle_pose()
        if np.linalg.norm(actual.position-target.position)>3:
            raise RuntimeError('Flight waypoint was not reached: target='+str(target.public())+' actual='+str(actual.public()))
        if abs((actual.yaw-target.yaw+180)%360-180)>8:
            raise HeadingTimeout(target.yaw, actual.yaw)

    def hold(self):
        self._on_thread()
        if self.control:
            self.target=self.vehicle_pose()

    def _landing_map_ground(self,p):
        ground=None
        if self.world.metadata.get('region')=='District01':
            from .district import DistrictAtlas
            if getattr(self,'_landing_atlas',None) is None:
                self._landing_atlas=DistrictAtlas(Path(__file__).resolve().parents[1])
            _,g,labels=self._landing_atlas.query([[p.x,p.y]])
            if labels[0]!=1 or not np.isfinite(g[0]):raise RuntimeError('Landing requires a known ground-candidate corridor')
            ground=float(g[0])
        elif hasattr(self.world,'calibration_labels'):
            i,j=self.world.index(p.position[:2])
            if not (0<=i<self.world.w and 0<=j<self.world.h) or self.world.calibration_labels[j,i]!=1:
                raise RuntimeError('Landing requires a known local Scene ground corridor')
            ground=float(self.world.ground[j,i])
        anchor=getattr(self,'ground_contact_anchor',None)
        if (ground is not None and anchor and abs(ground-anchor['mapGround'])<=.35
            and np.linalg.norm(p.position[:2]-np.asarray(anchor['positionENU'][:2]))<=anchor['maximumLandingRadius']):
            ground=float(anchor['ground'])
        return ground

    def _measure_landing(self,p,ground):
        from .flight_start import landing_ground_from_depth
        pitch=-120. if p.z-ground<3 else -90.
        self.client.simSetCameraPose(self.camera_name,self.airsim.Pose(self.airsim.Vector3r(),
            self.airsim.to_quaternion(np.radians(pitch),0,0)),vehicle_name=self.vehicle)
        estimates=[];last_error=None;previous_stamp=None
        for attempt in range(9):
            time.sleep(.2)
            camera_pose,camera,R,depth,stamp=self.capture()
            if attempt<2 or stamp==previous_stamp:continue
            previous_stamp=stamp
            try:
                if np.linalg.norm(self.vehicle_pose().position[:2]-p.position[:2])>.25:
                    raise RuntimeError('Vehicle drifted outside the measured landing footprint')
                measured,report=landing_ground_from_depth(camera_pose,camera,R,depth,ground,p.position[:2],
                                                          require_full_footprint=p.z-ground>=3)
                estimates.append((measured,report));estimates=estimates[-3:];last_error=None
                if len(estimates)==3 and np.ptp([item[0] for item in estimates])<.15:
                    ground=float(np.median([item[0] for item in estimates]))
                    report.update(ground=ground,frames=3,positionENU=p.position.tolist())
                    return ground,report
            except RuntimeError as exc:
                estimates=[];last_error=exc
                self.landing_diagnostics.append(dict(positionENU=p.position.tolist(),error=str(exc),
                    measurement=getattr(exc,'report',None)))
                self.landing_diagnostics=self.landing_diagnostics[-30:]
        if last_error:raise last_error
        raise RuntimeError('Landing depth did not stabilize across three consecutive fresh frames')

    def _settle_landing_hover(self):
        # Low instantaneous speed alone can occur at a turning point while the
        # controller is still correcting its position. Validate both conditions
        # before fixing the XY centre for three independent depth measurements.
        self.hold();self.command_speed=.6
        target=self.target;deadline=time.monotonic()+12;stable_since=None
        while time.monotonic()<deadline:
            if self.control_error:raise RuntimeError('Landing hover control failed: '+self.control_error)
            s=self.client.getMultirotorState(vehicle_name=self.vehicle);k=s.kinematics_estimated
            position=np.array([k.position.y_val,k.position.x_val,-k.position.z_val])
            speed=np.linalg.norm([k.linear_velocity.x_val,k.linear_velocity.y_val,k.linear_velocity.z_val])
            if speed<.1 and np.linalg.norm(position-target.position)<.1:
                if stable_since is None:stable_since=time.monotonic()
                if time.monotonic()-stable_since>=1.:return self.vehicle_pose()
            else:stable_since=None
            time.sleep(.1)
        raise RuntimeError('Landing hover position and velocity did not stabilize')

    def _landing_reposition(self,target):
        # Keep the existing hover controller and altitude; never teleport or
        # descend toward a candidate until its actual footprint is rechecked.
        current = self.vehicle_pose()
        if getattr(self, 'depth_guard_enabled', False):
            # The guard restores its target pitch even on rejection. Keep the
            # landing camera downward for the next footprint measurement.
            self._check_motion_depth(current, replace(target, pitch=-90.))
        distance = np.linalg.norm(current.position - target.position)
        self.command_speed=.6;self.target=target
        stamp=int(self.client.simGetCollisionInfo(vehicle_name=self.vehicle).time_stamp)
        deadline=time.monotonic()+max(15., distance/self.command_speed+6.);stable_since=None
        while time.monotonic()<deadline:
            if self.control_error:raise RuntimeError('Landing reposition control failed: '+self.control_error)
            actual=self.vehicle_pose();s=self.client.getMultirotorState(vehicle_name=self.vehicle)
            v=s.kinematics_estimated.linear_velocity
            collision=self.client.simGetCollisionInfo(vehicle_name=self.vehicle)
            if collision.has_collided and collision.time_stamp>stamp:raise RuntimeError('Collision during landing reposition')
            if np.linalg.norm(actual.position-target.position)<.15 and np.linalg.norm([v.x_val,v.y_val,v.z_val])<.15:
                if stable_since is None:stable_since=time.monotonic()
                if time.monotonic()-stable_since>=.5:
                    self.hold();return self.vehicle_pose()
            else:stable_since=None
            time.sleep(.1)
        raise RuntimeError('Landing reposition did not settle; hover retained')

    def _landing_column_clear(self, pose, clearance, measured_ground=None):
        from .flight_start import ground_column_height
        planner = self.landing_planner
        nav = planner.navigation or planner.world
        xy = pose.position[:2]
        i, j = nav.index(xy)
        if not (0 <= i < nav.w and 0 <= j < nav.h):
            return False
        ground = float(nav.ground[j, i])
        column = ground_column_height(planner, xy, clearance)
        if not np.isfinite([ground, column]).all() or column > ground + .5:
            return False
        return measured_ground is None or column <= measured_ground + .5

    def _choose_landing_footprint(self, origin, attempted, require_takeoff_column):
        from .flight_start import landing_frame_points, landing_ground_from_depth, nearby_landing_positions
        planner = self.landing_planner
        pose, camera, rotation, depth, _ = self.capture()
        current = self.vehicle_pose()
        points = landing_frame_points(pose, camera, rotation, depth)
        # Retain every return within one metre of any candidate. Reuse this
        # exposure across the search; the actual touchdown site gets fresh frames.
        around_origin = np.linalg.norm(points[:2] - origin.position[:2, None], axis=0)
        points = points[:, around_origin <= LANDING_SEARCH_RADIUS + 1. + 1e-8]
        landing_only = None
        for candidate in nearby_landing_positions(origin, radius=LANDING_SEARCH_RADIUS):
            if (candidate.x, candidate.y) in attempted or not self._landing_column_clear(candidate, 1.):
                continue
            if not planner.safe_segment(current.position, candidate.position, 1.):
                continue
            try:
                ground = self._landing_map_ground(candidate)
                if ground is None:
                    continue
                measured, _ = landing_ground_from_depth(
                    pose, camera, rotation, depth, ground, candidate.position[:2],
                    require_full_footprint=True, frame_points=points)
            except RuntimeError:
                continue
            if self._landing_column_clear(candidate, planner.cfg.clearance, measured):
                return candidate
            if landing_only is None and not require_takeoff_column:
                landing_only = candidate
        return landing_only

    def _recover_landing_footprint(self, origin, initial_error, progress, validated_origin=None):
        planner = getattr(self, 'landing_planner', None)
        if planner is None:
            raise initial_error
        attempted = set()
        while len(attempted) < 2:
            candidate = self._choose_landing_footprint(origin, attempted, validated_origin is not None)
            if candidate is None:
                if not attempted and validated_origin is not None:
                    if np.linalg.norm(self.vehicle_pose().position - origin.position) > .25:
                        raise RuntimeError('Vehicle drifted outside the validated landing footprint; hover retained')
                    ground, report = validated_origin
                    return origin, ground, report
                break
            current = self.vehicle_pose()
            if not planner.safe_segment(current.position, candidate.position, 1.):
                raise RuntimeError('Landing reposition corridor changed; hover retained')
            if progress:
                progress('Landing recovery: moving %.2f m to a measured flat footprint; altitude unchanged.' %
                         np.linalg.norm(candidate.position[:2] - current.position[:2]))
            attempted.add((candidate.x, candidate.y))
            actual = self._landing_reposition(candidate)
            entry = dict(requestedENU=candidate.position.tolist(), actualENU=actual.position.tolist(), afterMissionOnly=True)
            self.landing_recovery.append(entry)
            try:
                if not self._landing_column_clear(actual, 1.):
                    raise RuntimeError('Landing descent column at actual stop is not clear')
                mapped_ground = self._landing_map_ground(actual)
                if mapped_ground is None:
                    raise RuntimeError('Landing reference ground at actual stop is unknown')
                ground, report = self._measure_landing(actual, mapped_ground)
                entry.update(validated=True, takeoffColumnClear=self._landing_column_clear(actual, planner.cfg.clearance, ground))
                return actual, ground, report
            except RuntimeError as exc:
                entry.update(validated=False, error=str(exc))
        raise RuntimeError(f'No validated flat landing footprint within {LANDING_SEARCH_RADIUS:g} m; hover retained. {initial_error}')

    @property
    def landing_cleanup_pending(self):
        return getattr(self, '_landing_cleanup', None) is not None

    def _stop_landing_setpoints(self):
        self.control_stop.set()
        if self.control_worker:
            self.control_worker.join(timeout=2)
            if self.control_worker.is_alive():
                raise RuntimeError('Landing setpoint worker has not stopped; disarm and release deferred')

    def _finish_landing_cleanup(self):
        # Contact is already confirmed. Never resume motion while waiting for a
        # stopped worker, disarm acknowledgment, or readback of API release.
        cleanup = self._landing_cleanup
        self._stop_landing_setpoints()
        if not cleanup['disarmed']:
            state = self.client.getMultirotorState(vehicle_name=self.vehicle)
            k = state.kinematics_estimated
            position = np.array([k.position.y_val, k.position.x_val, -k.position.z_val])
            vel = k.linear_velocity
            at_rest = np.linalg.norm([vel.x_val, vel.y_val, vel.z_val]) < .2
            on_ground = state.landed_state == self.airsim.LandedState.Landed
            ground = cleanup['landingGround']
            if not on_ground and ground is not None and abs(position[2]-ground) < .75:
                from .flight_start import collision_confirms_ground
                collision = self.client.simGetCollisionInfo(vehicle_name=self.vehicle)
                on_ground = collision_confirms_ground(collision, position, ground)
            if not (at_rest and on_ground):
                raise RuntimeError('Ground contact is no longer confirmed; disarm deferred')
            try:
                disarmed = bool(self.client.armDisarm(False, vehicle_name=self.vehicle))
            except Exception:
                # A dropped reply may follow a successful disarm.
                disarmed = False
            if not disarmed:
                rotors = self.client.getRotorStates(vehicle_name=self.vehicle).rotors
                disarmed = bool(isinstance(rotors, list) and rotors and
                                all(np.isfinite(r['speed']) and abs(r['speed']) < 1. for r in rotors))
            if not disarmed:
                raise RuntimeError('Disarm was not confirmed')
            cleanup.update(disarmed=True, landedState=int(state.landed_state),
                           positionENU=position.tolist(), timestamp=int(state.timestamp))

        # A failed readback may follow a successful release. Reconcile that
        # state before sending another release on the next explicit retry.
        if not cleanup['releaseRequested'] or self._api_control_enabled():
            cleanup['releaseRequested'] = True
            try:
                self.client.enableApiControl(False, vehicle_name=self.vehicle)
            except Exception as exc:
                if self._api_control_enabled():
                    raise RuntimeError('API control release was not confirmed; shutdown is incomplete') from exc
            else:
                if self._api_control_enabled():
                    raise RuntimeError('API control release was not confirmed; shutdown is incomplete')
        self.last_landing = dict(groundContact=True, disarmed=True, apiControl=False, afterMissionOnly=True,
                                 landedState=cleanup['landedState'], positionENU=cleanup['positionENU'],
                                 timestamp=cleanup['timestamp'], landingGround=cleanup['landingGround'],
                                 groundMeasurement=cleanup['groundMeasurement'], recovery=self.landing_recovery,
                                 diagnostics=self.landing_diagnostics, descent=self.landing_descent)
        self._landing_cleanup = None
        self.stopped, self.control = True, False
        return self.last_landing

    def land(self,progress=None):
        if not self.control:
            if self.stopped and getattr(self, 'last_landing', None):
                return self.last_landing
            raise RuntimeError('Read-only observation cannot land the vehicle')
        self._on_thread()
        if self.landing_cleanup_pending:
            return self._finish_landing_cleanup()
        self.position_deadband=.05
        self.landing_descent = []
        try:
            p=self._settle_landing_hover();ground=self._landing_map_ground(p)
            self.landing_diagnostics=getattr(self,'landing_diagnostics',[])
            self.landing_recovery=getattr(self,'landing_recovery',[])
            measured_landing=None
            if ground is not None:
                # Recheck at the ACTUAL stop location, which may differ from home
                # after a guarded route stop. A high terrain estimate must not
                # leave the aircraft hovering indefinitely above the real ground.
                from .flight_start import LandingValidationError
                try:ground,measured_landing=self._measure_landing(p,ground)
                except LandingValidationError as exc:
                    if exc.reason!='uneven_surface':raise
                    if progress:progress(str(exc))
                    p,ground,measured_landing=self._recover_landing_footprint(p,exc,progress)
                else:
                    planner = getattr(self, 'landing_planner', None)
                    if (planner is not None and p.z-ground >= 3 and
                            not self._landing_column_clear(p, planner.cfg.clearance, ground)):
                        p,ground,measured_landing=self._recover_landing_footprint(
                            p,RuntimeError('Current landing site lacks takeoff clearance'),progress,(ground,measured_landing))
            # Only the built-in asynchronous landing waits for a long RPC.
            # The measured descent polls short state reads; a missing response
            # must surface promptly, just as it does during observation.
            rpc_timeout=180 if ground is None else 6
            self._replace_rpc_client(rpc_timeout)
            if ground is None:
                self._stop_landing_setpoints()
                self.client.landAsync(timeout_sec=120,vehicle_name=self.vehicle).join()
                if self.client.getMultirotorState(vehicle_name=self.vehicle).landed_state!=self.airsim.LandedState.Landed:
                    raise RuntimeError('Landing not confirmed; API control retained')
                contact=True
            else:
                # The packaged build's land() stalls above ground. Descend with the
                # same tested closed loop, then independently require fresh upward
                # contact, near-ground position and near-zero velocity before disarm.
                # A slight descent through the estimated surface accommodates
                # depth bias; actual collision/contact, not this setpoint, ends landing.
                self.command_speed=.6;self.target=Pose(p.x,p.y,ground-.15,p.yaw,p.pitch)
                stamp=int(self.client.simGetCollisionInfo(vehicle_name=self.vehicle).time_stamp)
                descent_started=time.monotonic();deadline=descent_started+90;stable_since=None;contact=False
                next_sample=descent_started
                progress_altitude=None
                progress_time=descent_started
                progress_stamp=0
                stalled_since=None;refinements=0
                while time.monotonic()<deadline:
                    if self.control_error:raise RuntimeError(self.control_error)
                    s=self.client.getMultirotorState(vehicle_name=self.vehicle);k=s.kinematics_estimated
                    c=self.client.simGetCollisionInfo(vehicle_name=self.vehicle)
                    velocity=np.linalg.norm([k.linear_velocity.x_val,k.linear_velocity.y_val,k.linear_velocity.z_val])
                    near=abs(-k.position.z_val-ground)<.75
                    fresh=c.time_stamp>stamp or abs(p.z-ground)<.75
                    from .flight_start import collision_confirms_ground
                    position=np.array([k.position.y_val,k.position.x_val,-k.position.z_val])
                    contact=bool(near and velocity<.2 and (s.landed_state==self.airsim.LandedState.Landed or
                        fresh and collision_confirms_ground(c,position,ground)))
                    now=time.monotonic()
                    # Leave contact/refinement to the near-ground checks. Above
                    # that zone, elapsed time without measured descent is a
                    # distinct failure, even when velocity telemetry is zero.
                    altitude=float(-k.position.z_val)
                    if altitude-ground<=1.5:
                        progress_altitude=None
                    elif progress_altitude is None or progress_altitude-altitude>=.25:
                        progress_altitude=altitude
                        progress_time=now
                        progress_stamp=int(s.timestamp)
                    elif now-progress_time>=8.:
                        drop=progress_altitude-altitude
                        reason='descent_stalled' if int(s.timestamp)>progress_stamp else 'descent_telemetry_stale'
                        self.landing_diagnostics.append(dict(reason=reason, elapsed=round(now-progress_time,2),
                            altitude=altitude, drop=drop, ground=ground, targetZ=self.target.z,
                            verticalSpeedENU=-float(k.linear_velocity.z_val), firstStamp=progress_stamp,
                            lastStamp=int(s.timestamp)))
                        self.landing_diagnostics=self.landing_diagnostics[-30:]
                        raise RuntimeError('%s: %.2f m altitude decrease in %.1f s (required 0.25 m); '
                                           'height above measured ground %.2f m, API control retained' %
                                           (reason,drop,now-progress_time,altitude-ground))
                    if now>=next_sample:
                        self.landing_descent.append(dict(elapsed=round(now-descent_started, 2),
                            positionENU=position.tolist(), targetZ=self.target.z, ground=ground,
                            speed=float(velocity), landedState=int(s.landed_state), contact=contact))
                        self.landing_descent=self.landing_descent[-24:]
                        next_sample=now+5.
                        if progress:
                            progress('降落中，距测量地面 %.2f 米，速度 %.2f 米/秒。' % (position[2]-ground,velocity))
                    if contact:
                        if stable_since is None:stable_since=time.monotonic()
                        if time.monotonic()-stable_since>=1:break
                    else:
                        stable_since=None
                        # A high-altitude depth bias can leave the descent target
                        # above the real surface. Remeasure from the stopped near-
                        # ground pose; never infer contact from low speed alone.
                        stalled=(near and velocity<.1 and np.linalg.norm(position[:2]-p.position[:2])<.25)
                        if stalled and refinements<2:
                            if stalled_since is None:stalled_since=time.monotonic()
                            if time.monotonic()-stalled_since>=2:
                                current=self.vehicle_pose();self.hold()
                                refined,report=self._measure_landing(current,ground)
                                if not np.isfinite(refined) or abs(refined-ground)>.75:
                                    raise RuntimeError('Near-ground landing measurement disagrees; hover retained')
                                self.landing_diagnostics.append(dict(reason='near_ground_remeasurement',
                                    previousGround=ground,ground=refined,positionENU=current.position.tolist()))
                                if progress:progress('Landing: near-ground depth refines surface %.3f -> %.3f m.'%(ground,refined))
                                ground=refined;measured_landing=report;refinements+=1;stalled_since=None
                                self.target=Pose(p.x,p.y,ground-.15,p.yaw,p.pitch)
                        else:stalled_since=None
                    time.sleep(.1)
                if not contact or stable_since is None or time.monotonic()-stable_since<1:
                    raise RuntimeError('Ground contact was not confirmed; hover retained')
            self._landing_cleanup = dict(landingGround=ground, groundMeasurement=measured_landing,
                                         disarmed=False, releaseRequested=False)
            return self._finish_landing_cleanup()
        except Exception:
            if self.landing_cleanup_pending:
                raise
            self.target=self.vehicle_pose()
            if not self.control_worker or not self.control_worker.is_alive():
                self.control_error=None;self.control_stop.clear()
                self.control_worker=threading.Thread(target=self._control_loop,daemon=True);self.control_worker.start()
            raise

    def close(self):
        if getattr(self, 'control_acquisition_pending', False):
            return
        if not self.control:
            _close_rpc(self.client)
            self.client = None
            self.stopped = True
            return
        if self.stopped: return
        self.stopped=True
        if self.control:
            self.hold()
            # In this packaged simulator releasing API while airborne causes a fall.
            # Keep hover active; hand off only through a short-lived local lease.
            self.lease_path.parent.mkdir(parents=True,exist_ok=True)
            self.lease_path.write_text(json.dumps(dict(created=time.time(),vehicle=self.vehicle,port=self.port,
                consumed=False,token=uuid.uuid4().hex,reason='coverage-owned hover; do not disable API while airborne')))

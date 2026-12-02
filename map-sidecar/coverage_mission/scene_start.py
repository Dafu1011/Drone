"""Explicit simulator initialization before takeoff; never part of mission flight."""
import math
import time
import numpy as np
from .flight_start import dataset_ground_start,dataset_ground_candidates,takeoff_target,ground_contact_anchor
from .district import atomic_json
from .m1.camera_fov import Pose


def _place_disarmed(adapter,pose):
    c=adapter.client;a=adapter.airsim;vehicle=adapter.vehicle
    stopped=a.KinematicsState()
    stopped.position=a.Vector3r(pose.y,pose.x,-pose.z)
    stopped.orientation=a.to_quaternion(0,0,math.radians(pose.yaw))
    stopped.linear_velocity=a.Vector3r();stopped.angular_velocity=a.Vector3r()
    stopped.linear_acceleration=a.Vector3r();stopped.angular_acceleration=a.Vector3r()
    c.simPause(True)
    try:c.simSetKinematics(stopped,True,vehicle_name=vehicle)
    finally:c.simPause(False)


def _settle_candidate(adapter,planner,pose,geometry,height,attempt):
    c=adapter.client;a=adapter.airsim;vehicle=adapter.vehicle
    deadline=time.monotonic()+6;stable_since=None
    while time.monotonic()<deadline:
        state=c.getMultirotorState(vehicle_name=vehicle);k=state.kinematics_estimated
        actual=np.array([k.position.y_val,k.position.x_val,-k.position.z_val])
        speed=np.linalg.norm([k.linear_velocity.x_val,k.linear_velocity.y_val,k.linear_velocity.z_val])
        actual_pose=Pose(float(actual[0]),float(actual[1]),float(actual[2]),pose.yaw,pose.pitch)
        attempt['lastObservation']=dict(positionENU=actual.tolist(),speed=float(speed),
            landedState=int(state.landed_state),mapGround=geometry['ground'],groundContactConfirmed=False)
        if (not np.isfinite(actual).all() or not np.isfinite(speed) or speed>5 or
            np.linalg.norm(actual[:2]-pose.position[:2])>1 or abs(actual[2]-geometry['ground'])>3):
            raise RuntimeError('Placement drift or fall; candidate rejected')
        stable=(state.landed_state==a.LandedState.Landed and np.linalg.norm(actual[:2]-pose.position[:2])<.4
                and speed<.2)
        if stable:
            if stable_since is None:stable_since=time.monotonic()
            if time.monotonic()-stable_since>=.5:
                # AirSim simGetCollisionInfo reads AND clears has_collided. Do
                # not consume it while the physics engine is still resolving a
                # landing; wait until position and velocity have settled first.
                actual_pose=adapter.vehicle_pose();collision=c.simGetCollisionInfo(vehicle_name=vehicle)
                contact=ground_contact_anchor(planner,actual_pose,collision)
                if contact is None:raise RuntimeError('Ground contact changed after settling')
                attempt['lastObservation']['groundContactConfirmed']=True
                takeoff_target(planner,actual_pose,height,contact)
                return state,actual_pose,collision,contact
        else:stable_since=None
        time.sleep(.1)
    raise RuntimeError('No stable local ground contact at this candidate')


def prepare_dataset_start(adapter,planner,start,height,progress=None,audit_path=None,max_offset=15.):
    adapter._on_thread();c=adapter.client;a=adapter.airsim;vehicle=adapter.vehicle
    if adapter.control or c.isApiControlEnabled(vehicle_name=vehicle):
        raise RuntimeError('Dataset setup requires an idle vehicle with API control released. '
                           'If the previous terminal is still running, press Ctrl+C there to retry landing. '
                           'If that process has exited, run: python search_main.py --recover . '
                           'After recovery succeeds, rerun the task command.')
    state=c.getMultirotorState(vehicle_name=vehicle)
    if state.landed_state!=a.LandedState.Landed:
        raise RuntimeError('Dataset setup requires a landed vehicle; an airborne vehicle will not be repositioned')
    if c.simIsPause():raise RuntimeError('Resume the simulator before dataset setup')
    pose,geometry=dataset_ground_start(planner,start['initialNED'],height,max_offset=max_offset)
    previous=adapter.vehicle_pose();started=time.monotonic()
    report=dict(**start,**geometry,status='preparing',previousENU=previous.position.tolist(),
                setupOnly=True,teleportUsed=True,excludedFromSearchBudget=True,excludedFromFlightTrajectory=True,
                excludedFromCoverage=True,wallSeconds=0.)
    if audit_path:atomic_json(audit_path,report)
    if progress:progress('Scene setup: %s task %s -> E %.2f / N %.2f; calibrated start adjustment %.2f m. Setup displacement is excluded from search time, flight and coverage.'%
                         (start['region'],start['taskId'],pose.x,pose.y,geometry['horizontalAdjustmentMetres']))
    acquired=False
    try:
        c.enableApiControl(True,vehicle_name=vehicle);acquired=True
        disarmed=bool(c.armDisarm(False,vehicle_name=vehicle))
        if not disarmed:
            # SimpleFlight can return false when it is already disarmed. Require
            # independent stopped-rotor evidence instead of treating false as success.
            try:
                rotors=c.getRotorStates(vehicle_name=vehicle).rotors
                stopped=isinstance(rotors,list) and bool(rotors) and all(np.isfinite(r['speed']) and abs(r['speed'])<1. for r in rotors)
            except Exception:stopped=False
            if not stopped:raise RuntimeError('Cannot confirm disarmed vehicle for scene setup')
        report['motorStopConfirmation']='disarm_acknowledged' if disarmed else 'landed_and_all_rotors_stopped'
        # Setup APIs do not require flight control. Release it before placement
        # so an old autopilot setpoint cannot compete with the disarmed setup.
        c.enableApiControl(False,vehicle_name=vehicle);acquired=False
        if c.isApiControlEnabled(vehicle_name=vehicle):raise RuntimeError('Setup could not release API control')
        report['placement']='paused_disarmed_kinematics_with_zero_velocity'
        report['attempts']=[];attempted=[];success=None
        for candidate,geometry in dataset_ground_candidates(planner,start['initialNED'],height,max_offset):
            if any(np.linalg.norm(candidate.position[:2]-xy)<1.5 for xy in attempted):continue
            if len(attempted)>=12:break
            attempted.append(candidate.position[:2].copy())
            attempt=dict(**geometry,status='placing');report['attempts'].append(attempt)
            if audit_path:atomic_json(audit_path,report)
            _place_disarmed(adapter,candidate)
            try:
                success=_settle_candidate(adapter,planner,candidate,geometry,height,attempt)
            except RuntimeError as exc:
                attempt.update(status='rejected',error=str(exc))
                if progress:progress('Setup candidate rejected; checking the next mapped column: '+str(exc))
                continue
            attempt['status']='ready';report.update(geometry);break
        if success is None:
            raise RuntimeError('Dataset start did not settle on verified ground after %d mapped candidates; no takeoff requested. '%len(attempted)+str(report['attempts'][-1].get('lastObservation') if attempted else 'No candidate'))
        state,actual_pose,collision,contact=success
        report['groundContactCalibration']=contact
        report['lastObservation']=report['attempts'][-1]['lastObservation']
        adapter.collision_stamp=collision.time_stamp;adapter.initial_collision_stamp=int(collision.time_stamp)
        report.update(status='ready',actualGroundENU=actual_pose.position.tolist(),simTimestamp=int(state.timestamp))
        if progress:progress('Scene setup verified: E %.2f / N %.2f; offset %.2f m; ground correction %.3f m; %d candidate(s).'%
            (actual_pose.x,actual_pose.y,report['horizontalAdjustmentMetres'],contact['offset'],len(attempted)))
    except BaseException as exc:
        report.update(status='failed',error=str(exc))
        # A failed setup must not strand the stopped body at an unverified point.
        if report.get('attempts'):
            try:
                _place_disarmed(adapter,previous)
                report['restoredPreviousENU']=previous.position.tolist()
            except Exception as restore:report['restoreError']=str(restore)
        raise
    finally:
        try:
            # Motors remain disarmed throughout this setup; flight control has not started.
            if acquired:c.enableApiControl(False,vehicle_name=vehicle)
        finally:
            report['wallSeconds']=round(time.monotonic()-started,3)
            adapter.scene_setup_report=report
            if audit_path:atomic_json(audit_path,report)
    return report

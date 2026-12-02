"""Independent, camera-only target audit. Never imported by search or planning.

Dataset truth is used only here for validation. The vehicle is not moved, no
API control is acquired, and probe frames never enter mission coverage.
"""
import argparse
import json
import time
from pathlib import Path

import numpy as np
from scipy.spatial.transform import Rotation

from .m1.camera_fov import Camera, Pose
from .recover_control import assert_no_controller, controller_inventory
from .search_targets import load_task, LocalVisualDetector
from .target_annotation import annotation


def main(argv=None):
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('task')
    p.add_argument('--camera', default='0')
    p.add_argument('--vehicle', default='')
    p.add_argument('--output', type=Path)
    p.add_argument('--skip-detector', action='store_true')
    args = p.parse_args(argv)
    import fast_rpc  # noqa: F401: local AirSim compatibility
    import airsim
    from mapping import rotation
    from scene_identity import scene_identity

    root = Path(__file__).resolve().parents[1]
    assert_no_controller(controller_inventory(), root)
    client = airsim.MultirotorClient(timeout_value=15)
    state = client.getMultirotorState(vehicle_name=args.vehicle)
    if (client.isApiControlEnabled(vehicle_name=args.vehicle)
            or state.landed_state != airsim.LandedState.Landed
            or client.simIsPause()):
        raise RuntimeError('Target audit requires an idle, landed, unpaused simulator')
    task = load_task(root, args.task)
    truth = annotation(root, args.task)
    target = np.asarray(truth['pointENU'], float)
    detector = None if args.skip_detector else LocalVisualDetector(task)
    if detector:
        detector.check_available()
    folder = args.output or root/'coverage_runs/target-audits'/(
        time.strftime('%Y%m%d-%H%M%S')+'-task-'+task['id'])
    folder.mkdir(parents=True, exist_ok=False)
    vehicle = client.simGetVehiclePose(vehicle_name=args.vehicle)
    original = client.simGetCameraInfo(args.camera, vehicle_name=args.vehicle).pose
    origin = np.array([vehicle.position.x_val, vehicle.position.y_val, vehicle.position.z_val])
    q = vehicle.orientation
    body = rotation([q.x_val, q.y_val, q.z_val, q.w_val])
    cv_from_local = np.array([[0, 1, 0], [0, 0, 1], [1, 0, 0.]])
    ned_from_enu = np.array([[0, 1, 0], [1, 0, 0], [0, 0, -1.]])
    report = dict(task=task['id'], region=task['region'], description=task['description'],
                  targetENU=target.tolist(), reference=task['reference'],
                  sceneFingerprint=scene_identity(client), cameraOnly=True,
                  creditedToSearch=False, vehicleMoved=False, frames=[],
                  conclusion='Pending independent visual review; detector scores are not ground truth')

    def assert_idle():
        current = client.simGetVehiclePose(vehicle_name=args.vehicle).position
        displacement = np.linalg.norm(np.array([current.x_val, current.y_val, current.z_val])-origin)
        if client.isApiControlEnabled(vehicle_name=args.vehicle) or displacement > .1:
            raise RuntimeError('Vehicle/controller changed during independent camera audit')

    def set_world(position, matrix):
        assert_idle()
        offset = body.T @ (position-origin)
        quat = Rotation.from_matrix(body.T @ matrix).as_quat()
        error = np.full(3, np.inf)
        for _ in range(4):
            client.simSetCameraPose(args.camera, airsim.Pose(
                airsim.Vector3r(*map(float, offset)),
                airsim.Quaternionr(*map(float, quat))), vehicle_name=args.vehicle)
            actual = client.simGetCameraInfo(args.camera, vehicle_name=args.vehicle).pose.position
            error = position-np.array([actual.x_val, actual.y_val, actual.z_val])
            if np.linalg.norm(error) < .015:
                break
            offset += body.T @ error
        if np.linalg.norm(error) > .03:
            raise RuntimeError('Independent camera positioning failed')

    def save():
        (folder/'audit.json').write_text(json.dumps(report, ensure_ascii=False, indent=2), encoding='utf-8')

    try:
        # Cardinal and diagonal views at two distances avoid assuming which
        # side of a facade is visible. No live search state is used or updated.
        for radius in (16., 30.):
            for bearing in range(0, 360, 45):
                angle = np.radians(bearing)
                xyz = target + [radius*np.sin(angle), radius*np.cos(angle), 2.]
                delta = target-xyz
                view = Pose(*map(float, xyz),
                            float(np.degrees(np.arctan2(delta[0], delta[1])) % 360),
                            float(np.degrees(np.arctan2(delta[2], np.linalg.norm(delta[:2])))))
                cam = Camera()
                set_world(ned_from_enu @ xyz, ned_from_enu @ cam.rotation(view).T @ cv_from_local)
                time.sleep(.15)
                requests = [airsim.ImageRequest(args.camera, airsim.ImageType.Scene, False, True),
                            airsim.ImageRequest(args.camera, airsim.ImageType.DepthPlanar, True, False)]
                client.simGetImages(requests, vehicle_name=args.vehicle)  # discard stale render
                rgb, depth_frame = client.simGetImages(requests, vehicle_name=args.vehicle)
                assert_idle()
                if min(rgb.width, rgb.height, depth_frame.width, depth_frame.height) < 2:
                    raise RuntimeError('Empty target audit frame')
                q = depth_frame.camera_orientation
                matrix = cv_from_local @ rotation([q.x_val, q.y_val, q.z_val, q.w_val]).T @ ned_from_enu
                pos = depth_frame.camera_position
                pose = Pose(pos.y_val, pos.x_val, -pos.z_val, view.yaw, view.pitch)
                camera = Camera(depth_frame.width, depth_frame.height,
                                float(client.simGetCameraInfo(args.camera, vehicle_name=args.vehicle).fov))
                depth = np.asarray(depth_frame.image_data_float).reshape(camera.height, camera.width)
                content = bytes(rgb.image_data_uint8)
                name = 'view-%02d-r%02d-b%03d.png' % (len(report['frames']), radius, bearing)
                (folder/name).write_bytes(content)
                frame = dict(rgb=content, rgb_shape=(rgb.width, rgb.height), rgb_stamp=int(rgb.time_stamp),
                             depth=depth, pose=pose, camera=camera, R=matrix, stamp=int(depth_frame.time_stamp))
                _, _, uv, axial, _ = camera.project(target[None], pose, matrix)
                x, y = np.rint(uv[0]).astype(int)
                measured = float(depth[np.clip(y, 0, camera.height-1), np.clip(x, 0, camera.width-1)])
                row = dict(image=name, camera=pose.public(), width=camera.width, height=camera.height,
                           targetPixel=uv[0].tolist(), expectedAxialDepth=float(axial[0]),
                           measuredAxialDepth=measured if np.isfinite(measured) else None)
                if detector:
                    try:
                        row['detection'] = detector.detect(frame, timeout=15.)
                    except Exception as exc:
                        row['detection'] = dict(valid=False, error=type(exc).__name__+': '+str(exc))
                report['frames'].append(row)
                save()
                print(json.dumps(dict(image=name, camera=pose.public(), detection=row.get('detection')),
                                 ensure_ascii=False), flush=True)
    except BaseException as exc:
        report['error'] = type(exc).__name__+': '+str(exc)
        raise
    finally:
        try:
            q = original.orientation
            position = np.array([original.position.x_val, original.position.y_val, original.position.z_val])
            set_world(position, rotation([q.x_val, q.y_val, q.z_val, q.w_val]))
            actual = client.simGetCameraInfo(args.camera, vehicle_name=args.vehicle).pose.position
            report['cameraRestoreError'] = float(np.linalg.norm(
                np.array([actual.x_val, actual.y_val, actual.z_val])-position))
            now = client.simGetVehiclePose(vehicle_name=args.vehicle).position
            report['vehicleDisplacement'] = float(np.linalg.norm(np.array([now.x_val, now.y_val, now.z_val])-origin))
            report['apiControlAfter'] = bool(client.isApiControlEnabled(vehicle_name=args.vehicle))
        except Exception as exc:
            report['restoreError'] = type(exc).__name__+': '+str(exc)
            raise
        finally:
            save()
    print('Target audit: '+str(folder/'audit.json'), flush=True)


if __name__ == '__main__':
    main()

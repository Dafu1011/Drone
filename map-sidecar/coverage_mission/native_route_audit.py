"""Independently integrate a saved route's views over native ground-cell centers."""
import numpy as np
from scipy.ndimage import label

from .m1.camera_fov import Camera, Pose
from .prediction import _geometry, _known, _ray_world, optical_ground_los


def audit_native_route(world, result, layer):
    """Re-evaluate every distinct frame pose. No measured coverage is generated."""
    route = layer['route']
    options = result['options']
    saved = result['world']
    if (saved['name'] != world.name or (saved['height'], saved['width']) != world.target.shape or
            saved['resolution'] != world.resolution or saved['rowOrder'] != 'south-to-north' or
            not np.allclose(saved['bounds'], world.bounds, rtol=0, atol=1e-7)):
        raise ValueError('Native grid registration differs from the saved prediction')
    camera = Camera(hfov=options['hfov'], max_range=options['maxRange'])
    rays = _ray_world(world, reviewed_ground=True) if options.get('cameraOcclusion', True) else None
    target = np.asarray(world.target, bool)
    known = target & _known(world)
    cell_area = float(world.resolution)**2
    target_area = float(target.sum()) * cell_area
    known_area = float(known.sum()) * cell_area
    if (not np.isclose(target_area, result['targetArea'], atol=1e-6, rtol=0) or
            not np.isclose(known_area, result['knownTargetArea'], atol=1e-6, rtol=0)):
        raise ValueError('Native candidate or known-ground area differs from the saved prediction')

    # The terminal-column filter belongs to the optical ray test.
    candidates = np.flatnonzero(known if rays is None else known & (rays.surface <= world.ground + 1e-7))
    points = world.points[candidates]
    covered = np.zeros(len(points), bool)
    poses = set()
    for frame in route['frames']:
        pose = Pose(**frame['pose'])
        if not np.isfinite([pose.x, pose.y, pose.z, pose.yaw, pose.pitch]).all():
            raise ValueError('Route frame contains a nonfinite pose')
        if pose in poses:
            continue
        poses.add(pose)
        remaining = np.flatnonzero(~covered)
        fov, in_range = _geometry(camera, pose, points[remaining])
        eligible = remaining[fov & in_range]
        if rays is not None:
            visible, _ = optical_ground_los(rays, pose.position, points[eligible])
            eligible = eligible[visible]
        covered[eligible] = True

    covered_area = float(covered.sum()) * cell_area
    unseen = target.copy()
    unseen.flat[candidates[covered]] = False
    components, count = label(unseen)  # Four-neighbor connectivity on native cells.
    largest = int(np.bincount(components.ravel())[1:].max()) * cell_area if count else 0.
    sampled = float(route['coveredArea'])
    return dict(nativeResolution=float(world.resolution), sampledResolution=result.get('effectiveCellSize'),
                targetArea=target_area, knownTargetArea=known_area, unknownTargetArea=target_area-known_area,
                frameCount=len(route['frames']), distinctPoseCount=len(poses), nativePredictedArea=covered_area,
                nativeCoverage=covered_area / target_area if target_area else None,
                nativeKnownCoverage=covered_area / known_area if known_area else None,
                nativeUncoveredArea=target_area-covered_area, knownUncoveredArea=known_area-covered_area,
                largestNativeUncoveredArea=largest, connectivity=4,
                sampledPredictedArea=sampled, sampledCoverage=sampled / target_area if target_area else None,
                sampledMinusNativeArea=sampled-covered_area, predictionOnly=True, actualObservedArea=0.,
                cameraOcclusion=rays is not None,
                method='All native known candidate cell centers at saved frame poses; rectilinear FoV, '
                       'range' + (' and conservative reviewed 2.5D line of sight.' if rays is not None
                                  else ' with camera occlusion disabled.'))

"""Native-grid evidence from calibrated, timestamped DepthPlanar frames.

Prediction cells, route progress and RGB never establish coverage.  The upper
height field is only a geometric reference: no DSM line-of-sight test gates a
real depth observation, including observations through gaps under raised tops.
"""
import math

import cv2
import numpy as np


class ExplorationEvidence:
    """Keep measured ground coverage separate from upper/lower display evidence.

    ``R`` in :meth:`observe` maps ENU world vectors to camera coordinates; depth
    is optical-axis distance, not Euclidean range.  ``preview`` is accepted for
    integration but deliberately contributes no evidence or area credit.
    """

    depth_tolerance = .25
    max_obstacle_hits = 1200

    def __init__(self, world, preview=None):
        self.world = world
        self.n = int(world.target.size)
        self.target = np.asarray(world.target, bool).ravel().copy()
        self.ground = np.asarray(world.ground, float).ravel().copy()
        self.surface = np.asarray(world.surface, float).ravel().copy()
        self.ground_known = np.isfinite(self.ground) & np.isfinite(self.surface)
        if hasattr(world, 'known'):
            self.ground_known &= np.asarray(world.known, bool).ravel()
        self.raised = (np.isfinite(self.surface) & np.isfinite(self.ground) &
                       (self.surface - self.ground > 2.))
        yy, xx = np.indices(world.target.shape)
        self.xy = np.column_stack((world.bounds[0] + (xx.ravel()+.5)*world.resolution,
                                   world.bounds[1] + (yy.ravel()+.5)*world.resolution))
        self.ground_seen = np.zeros(self.n, bool)
        self.top_seen = np.zeros(self.n, bool)
        self.lower_seen = np.zeros(self.n, bool)
        self.current_visible = np.zeros(self.n, bool)
        self.current_blocked = np.zeros(self.n, bool)
        self.current_quality_limited = np.zeros(self.n, bool)
        self.current_unknown = self.target & ~self.ground_known
        self.current_out_of_view = self.target.copy()
        self.frames = 0
        self.stamp = None
        self.elapsed = None
        self.camera_pose = None
        self.vehicle_pose = None
        self.obstacle_hits = []
        self.last_observation = None
        self.quality_thresholds = None
        self.revisions = dict(evidence=0, ground=0, upper=0, lower=0)

    @property
    def blue(self):
        return self.raised & self.top_seen & ~self.lower_seen & ~self.ground_seen

    @staticmethod
    def _pose(pose):
        if isinstance(pose, dict):
            position = np.array([pose['x'], pose['y'], pose['z']], float)
            source = pose
        else:
            position = np.asarray(pose.position, float)
            source = pose.public() if hasattr(pose, 'public') else {}
        if position.shape != (3,) or not np.isfinite(position).all():
            raise ValueError('Pose must contain a finite ENU position')
        result = dict(zip(('x', 'y', 'z'), map(float, position)))
        for key in ('yaw', 'pitch', 'roll'):
            if key in source:
                value = float(source[key])
                if not np.isfinite(value):
                    raise ValueError('Pose orientation must be finite')
                result[key] = value
        return position, result

    def _validate(self, camera, camera_pose, R, depth, stamp, elapsed, vehicle_pose):
        if isinstance(stamp, (bool, str)) or not isinstance(stamp, (int, float, np.number)):
            raise ValueError('Frame timestamp must be numeric')
        # Preserve nanosecond integers; float conversion would alias nearby frames.
        stamp = int(stamp) if isinstance(stamp, (int, np.integer)) else float(stamp)
        if not np.isfinite(stamp) or stamp < 0:
            raise ValueError('Frame timestamp must be finite and nonnegative')
        if self.stamp is not None and stamp <= self.stamp:
            raise ValueError('Duplicate or regressing frame timestamp')
        elapsed = float(elapsed)
        if not np.isfinite(elapsed) or elapsed < 0:
            raise ValueError('Elapsed time must be finite and nonnegative')
        if self.elapsed is not None and elapsed < self.elapsed:
            raise ValueError('Regressing elapsed time')
        width, height = int(camera.width), int(camera.height)
        if width != camera.width or height != camera.height or min(width, height) < 2:
            raise ValueError('Invalid camera dimensions')
        K = np.asarray(camera.K, float)
        if (K.shape != (3, 3) or not np.isfinite(K).all() or K[0, 0] <= 0 or K[1, 1] <= 0 or
                not np.allclose(K[2], [0., 0., 1.]) or abs(np.linalg.det(K)) < 1e-9):
            raise ValueError('Invalid camera intrinsics')
        dist = np.asarray(getattr(camera, 'dist', np.zeros(5)), float).ravel()
        if len(dist) not in (4, 5, 8, 12, 14) or not np.isfinite(dist).all():
            raise ValueError('Invalid camera distortion')
        R = np.asarray(R, float)
        if (R.shape != (3, 3) or not np.isfinite(R).all() or
                not np.allclose(R @ R.T, np.eye(3), atol=1e-4) or
                not np.isclose(np.linalg.det(R), 1., atol=1e-4)):
            raise ValueError('Invalid world-to-camera rotation')
        for field in ('max_range', 'max_gsd', 'min_incidence'):
            if not np.isfinite(float(getattr(camera, field))):
                raise ValueError('Invalid camera observation limits')
        if camera.max_range <= .1 or camera.max_gsd <= 0 or not 0 <= camera.min_incidence <= 1:
            raise ValueError('Invalid camera observation limits')
        depth = np.asarray(depth, float)
        if depth.shape != (height, width):
            raise ValueError('DepthPlanar frame does not match camera dimensions')
        valid = np.isfinite(depth) & (depth > .1) & (depth <= camera.max_range)
        if not valid.any():
            raise ValueError('DepthPlanar frame has no valid finite samples')
        position, camera_public = self._pose(camera_pose)
        _, vehicle_public = self._pose(vehicle_pose)
        camera_public['rotationWorldToCamera'] = R.tolist()
        return depth, valid, R, position, camera_public, vehicle_public, stamp, elapsed

    @staticmethod
    def _project(camera, position, R, points):
        relative = points-position
        local = relative @ R.T
        axial = local[:, 2]
        if np.any(getattr(camera, 'dist', 0)):
            rvec, _ = cv2.Rodrigues(R)
            uv, _ = cv2.projectPoints(np.ascontiguousarray(points), rvec, -R @ position,
                                      camera.K, camera.dist)
            uv = uv.reshape(-1, 2)
        else:
            homogeneous = local @ np.asarray(camera.K).T
            uv = homogeneous[:, :2] / np.maximum(axial[:, None], 1e-12)
        fov = ((axial > .1) & np.isfinite(uv).all(axis=1) & (uv[:, 0] >= 0) &
               (uv[:, 0] < camera.width-1) & (uv[:, 1] >= 0) & (uv[:, 1] < camera.height-1))
        distance = np.linalg.norm(relative, axis=1)
        incidence = (position[2]-points[:, 2])/np.maximum(distance, 1e-9)
        gsd = distance/min(camera.K[0, 0], camera.K[1, 1])/np.maximum(incidence, .001)
        quality = ((distance <= camera.max_range) & (incidence >= camera.min_incidence) &
                   (gsd <= camera.max_gsd))
        return fov, quality, uv, distance, gsd, incidence

    @staticmethod
    def _rays(camera, R, uv):
        """World rays with camera forward component exactly one (axial depth)."""
        if np.any(getattr(camera, 'dist', 0)):
            xy = cv2.undistortPoints(np.ascontiguousarray(uv).reshape(-1, 1, 2),
                                     camera.K, camera.dist).reshape(-1, 2)
            local = np.column_stack((xy, np.ones(len(xy))))
        else:
            local = np.column_stack((uv, np.ones(len(uv)))) @ np.linalg.inv(camera.K).T
        return local @ R

    def _support(self, camera, position, R, depth, points):
        fov, quality, uv, distance, gsd, incidence = self._project(camera, position, R, points)
        x = np.clip(np.nan_to_num(uv[:, 0], nan=0), 0, camera.width-2).astype(int)
        y = np.clip(np.nan_to_num(uv[:, 1], nan=0), 0, camera.height-2).astype(int)
        offsets = np.array([[0, 0], [1, 0], [0, 1], [1, 1]])
        pixels = np.column_stack((x, y))[:, None, :] + offsets[None, :, :]
        sample = depth[pixels[:, :, 1], pixels[:, :, 0]]
        rays = self._rays(camera, R, pixels.reshape(-1, 2)).reshape(-1, 4, 3)
        # Each neighbour intersects the local horizontal reference at a different
        # axial distance when the camera is tilted. Comparing all to the centre
        # depth would incorrectly reject an exact, unobstructed sloping image.
        denominator = rays[:, :, 2]
        with np.errstate(divide='ignore', invalid='ignore'):
            expected = (points[:, 2, None]-position[2])/denominator
        valid = (np.isfinite(sample) & (sample > .1) & (sample <= camera.max_range) &
                 np.isfinite(expected) & (expected > .1))
        # Geometric depth agreement is separate from image-quality acceptance.
        # Out-of-range or unsupported pixels must never become quality evidence.
        eligible = fov & (distance <= camera.max_range)
        agree = (eligible & valid.all(axis=1) &
                 (np.abs(sample-expected) <= self.depth_tolerance).all(axis=1))
        blocked = (eligible & valid.all(axis=1) &
                   (sample < expected-self.depth_tolerance).all(axis=1))
        return agree, blocked, quality, gsd > camera.max_gsd, incidence < camera.min_incidence

    def _layer(self, camera, position, R, depth, heights, eligible):
        confirmed, blocked, in_view, quality_limited = (np.zeros(self.n, bool) for _ in range(4))
        reasons = dict(gsd=np.zeros(self.n, bool), incidence=np.zeros(self.n, bool))
        ids = np.flatnonzero(eligible & np.isfinite(heights))
        if not len(ids):
            return confirmed, blocked, in_view, quality_limited, reasons
        points = np.column_stack((self.xy[ids], heights[ids]))
        fov, _, _, distance, _, _ = self._project(camera, position, R, points)
        in_view[ids] = fov & (distance <= camera.max_range)
        centre_ids = np.flatnonzero(in_view[ids])
        if not len(centre_ids):
            return confirmed, blocked, in_view, quality_limited, reasons
        centre_agree, centre_blocked, centre_quality, gsd_failed, incidence_failed = self._support(
            camera, position, R, depth, points[centre_ids])
        blocked[ids[centre_ids]] = centre_blocked
        candidates = centre_ids[centre_agree]
        if not len(candidates):
            return confirmed, blocked, in_view, quality_limited, reasons
        points = points[candidates]
        agree = np.ones(len(points), bool)
        quality = centre_quality[centre_agree].copy()
        gsd_failed = gsd_failed[centre_agree].copy()
        incidence_failed = incidence_failed[centre_agree].copy()
        quarter = self.world.resolution*.25
        for dx, dy in ((-quarter, -quarter), (-quarter, quarter), (quarter, -quarter), (quarter, quarter)):
            offset = points + np.array([dx, dy, 0.])
            supported, _, accepted_quality, poor_gsd, poor_incidence = self._support(camera, position, R, depth, offset)
            agree &= supported
            quality &= accepted_quality
            gsd_failed |= poor_gsd
            incidence_failed |= poor_incidence
        confirmed[ids[candidates[agree & quality]]] = True
        poor = agree & ~quality
        quality_limited[ids[candidates[poor]]] = True
        reasons['gsd'][ids[candidates[poor & gsd_failed]]] = True
        reasons['incidence'][ids[candidates[poor & incidence_failed]]] = True
        return confirmed, blocked, in_view, quality_limited, reasons

    def _obstacle_points(self, camera, position, R, depth, valid):
        step = max(1, int(math.ceil(math.sqrt(depth.size/self.max_obstacle_hits))))
        yy, xx = np.indices(depth.shape)
        selected = valid & (yy % step == step//2) & (xx % step == step//2)
        uv = np.column_stack((xx[selected], yy[selected]))
        if not len(uv):
            return []
        relative = self._rays(camera, R, uv)*depth[selected, None]
        points = position+relative
        inside = ((points[:, 0] >= self.world.bounds[0]) & (points[:, 0] < self.world.bounds[2]) &
                  (points[:, 1] >= self.world.bounds[1]) & (points[:, 1] < self.world.bounds[3]) &
                  (np.linalg.norm(relative, axis=1) <= camera.max_range))
        points = points[inside]
        ij = self.world.index(points)
        ids = ij[:, 1]*self.world.w+ij[:, 0]
        return [dict(cellId=int(cell), x=float(p[0]), y=float(p[1]), z=float(p[2]))
                for cell, p in zip(ids, points)]

    def observe(self, camera, camera_pose, R, depth, stamp, elapsed, vehicle_pose):
        """Accept one real depth frame, or reject it without changing evidence.

        Invalid pixels are unknown; a wholly invalid frame is rejected. Every
        credited native ground cell needs five subcell positions, each supported
        by all four neighbouring depth pixels, with acceptable imaging quality.
        """
        try:
            depth, valid, R, position, camera_public, vehicle_public, stamp, elapsed = self._validate(
                camera, camera_pose, R, depth, stamp, elapsed, vehicle_pose)
            lower, blocked, in_view, quality_limited, quality_reasons = self._layer(camera, position, R, depth, self.ground,
                                                  self.target | self.raised)
            upper, _, _, _, _ = self._layer(camera, position, R, depth, self.surface,
                                      np.isfinite(self.surface))
            obstacle_hits = self._obstacle_points(camera, position, R, depth, valid)
        except (ValueError, TypeError, AttributeError, KeyError, OverflowError, np.linalg.LinAlgError, cv2.error) as exc:
            return dict(accepted=False, reason=str(exc), newGroundCells=0, newGroundArea=0., obstacleHits=[])
        confirmed = lower & self.target & self.ground_known
        new_ground = confirmed & ~self.ground_seen
        new_upper = upper & ~self.top_seen
        new_lower = lower & self.raised & ~self.lower_seen
        self.ground_seen |= confirmed
        self.top_seen |= upper
        self.lower_seen |= lower & self.raised
        self.current_visible = confirmed
        self.current_blocked = blocked & self.target & self.ground_known
        self.current_quality_limited = quality_limited & self.target & self.ground_known
        self.current_unknown = (self.target & ~self.ground_known) | (
            in_view & self.target & ~confirmed & ~self.current_blocked & ~self.current_quality_limited)
        self.current_out_of_view = self.target & ~in_view
        self.frames += 1
        self.stamp, self.elapsed = stamp, elapsed
        self.camera_pose, self.vehicle_pose = camera_public, vehicle_public
        self.obstacle_hits = obstacle_hits
        self.revisions['evidence'] += 1
        self.revisions['ground'] += int(new_ground.any())
        self.revisions['upper'] += int(new_upper.any())
        self.revisions['lower'] += int(new_lower.any())
        self.quality_thresholds = dict(maxGsdMetersPerPixel=float(camera.max_gsd),
            minIncidenceCosine=float(camera.min_incidence), maxRangeMeters=float(camera.max_range),
            depthToleranceMeters=float(self.depth_tolerance), subcellSamples=5, neighboursPerSample=4,
            referenceSurface='horizontal native ground hypothesis')
        poor_count = int(self.current_quality_limited.sum())
        quality_diagnostics = dict(depthSupportedButQualityLimited=poor_count,
            gsdLimitedCells=int((quality_reasons['gsd'] & self.current_quality_limited).sum()),
            incidenceLimitedCells=int((quality_reasons['incidence'] & self.current_quality_limited).sum()),
            bothLimitsFailedCells=int((quality_reasons['gsd'] & quality_reasons['incidence'] & self.current_quality_limited).sum()),
            previouslySeenQualityLimitedCells=int((self.current_quality_limited & self.ground_seen).sum()),
            reasonCountsMayOverlap=True)
        result = dict(accepted=True, reason=None, stamp=stamp, elapsed=elapsed,
                      newGroundCells=int(new_ground.sum()),
                      newGroundArea=float(new_ground.sum()*self.world.resolution**2),
                      visibleGroundCells=int(confirmed.sum()), blockedGroundCells=int(self.current_blocked.sum()),
                      qualityLimitedCells=poor_count, qualityLimitedArea=float(poor_count*self.world.resolution**2),
                      qualityDiagnostics=quality_diagnostics, qualityThresholds=dict(self.quality_thresholds),
                      newTopCells=int(new_upper.sum()), blueCells=int(self.blue.sum()),
                      validDepthPixels=int(valid.sum()), obstacleHits=obstacle_hits)
        self.last_observation = {key: value for key, value in result.items() if key != 'obstacleHits'}
        return result

    def metrics(self):
        cell_area = self.world.resolution**2
        target = float(self.target.sum()*cell_area)
        covered = float((self.ground_seen & self.target).sum()*cell_area)
        return dict(coveredArea=covered, targetArea=target, remainingArea=max(0., target-covered),
                    coverage=covered/target if target else 0., frames=self.frames,
                    knownGroundArea=float((self.ground_known & self.target).sum()*cell_area),
                    blueArea=float(self.blue.sum()*cell_area),
                    currentVisibleArea=float(self.current_visible.sum()*cell_area),
                    currentBlockedArea=float(self.current_blocked.sum()*cell_area),
                    currentUnknownArea=float(self.current_unknown.sum()*cell_area),
                    outOfViewArea=float(self.current_out_of_view.sum()*cell_area),
                    qualityLimitedCells=int(self.current_quality_limited.sum()),
                    qualityLimitedArea=float(self.current_quality_limited.sum()*cell_area),
                    unconfirmedQualityLimitedArea=float((self.current_quality_limited & ~self.ground_seen).sum()*cell_area),
                    coverageDomain='depth_confirmed_native_target_ground',
                    geometryComplete=False)

    def states(self):
        state = np.zeros(self.n, np.uint8)
        state[self.target] = 1
        state[self.current_unknown & self.target] = 4
        state[self.current_blocked & self.target] = 3
        # Cumulative green survives the independent latest-view yellow overlay.
        state[self.ground_seen & self.target] = 2
        state[self.blue] = 6
        return state.tolist()

    def public(self, full=True):
        result = dict(grid=dict(bounds=list(map(float, self.world.bounds)),
                                resolution=float(self.world.resolution), width=int(self.world.w),
                                height=int(self.world.h), nativeStride=1, rowOrder='south-to-north'),
                      metrics=self.metrics(), cameraPose=self.camera_pose, vehiclePose=self.vehicle_pose,
                      stamp=self.stamp, elapsed=self.elapsed, revisions=dict(self.revisions),
                      lastObservation=self.last_observation,
                      qualityThresholds=dict(self.quality_thresholds) if self.quality_thresholds else None,
                      qualityMeaning='Latest valid frame: all five native subcell samples have four-neighbour '
                                     'DepthPlanar agreement in range and FoV, but GSD or incidence limits fail. '
                                     'Known candidate ground only; no coverage credit. Not RGB sharpness or detection confidence.',
                      statePriority='Historical confirmed ground remains green. Quality-limited is a separate current-frame '
                                    'overlay; missing depth, geometry unknown and occlusion are never quality-limited.',
                      underlayerMeaning='Depth-confirmed upper surface with an unconfirmed lower hypothesis; '
                                        'not semantic vegetation, verified free space, or added ground coverage.')
        if full:
            result.update(states=self.states(), seenCells=np.flatnonzero(self.ground_seen).tolist(),
                          visibleCells=np.flatnonzero(self.current_visible).tolist(),
                          blockedCells=np.flatnonzero(self.current_blocked).tolist(),
                          qualityLimitedCells=np.flatnonzero(self.current_quality_limited).tolist(),
                          blueCells=np.flatnonzero(self.blue).tolist(),
                          unknownCells=np.flatnonzero(self.current_unknown).tolist(),
                          outOfViewCells=np.flatnonzero(self.current_out_of_view).tolist(),
                          topSeenCells=np.flatnonzero(self.top_seen).tolist(),
                          lowerConfirmedCells=np.flatnonzero(self.lower_seen).tolist())
        return result

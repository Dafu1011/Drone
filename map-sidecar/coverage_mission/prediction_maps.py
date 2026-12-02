"""Export Scene-sized native G/H/F maps without observation or flight control.

Numeric rasters retain the calibrated planning grid; the separate RGB imagery
may be finer. PNG overlays are north-up, while numeric rows increase northward.
"""
import argparse
import hashlib
import json
from pathlib import Path
import time

import numpy as np
from PIL import Image
from scipy.ndimage import maximum_filter

from .prediction import _known, _safe_mask, _validate_world

SCENES = tuple('Scene'+str(i) for i in range(1, 7))

FLYABILITY_CLASSES = (
    (0, 'unknownHeight', '本格障碍高度未知', '#9199a0', 190),
    (1, 'safe', '满足该高度的地图安全间距', '#24a985', 155),
    (2, 'insideObstacle', '飞行高度落入障碍本体', '#c54c54', 200),
    (3, 'verticalClearance', '顶部垂直净空不足', '#d98245', 180),
    (4, 'lateralClearance', '邻近障碍的安全间距不足', '#e4af40', 155),
    (5, 'unknownNeighbour', '安全范围内存在未知高度', '#827b9d', 170),
    (6, 'roiBoundary', '安全范围越出地图边界', '#626f7c', 155),
)
GROUND_CLASSES = (
    (1, 'knownGround', '已校准候选地面', '#54b5cb', 130),
    (2, 'unknownGround', '待校准候选地面', '#9199a0', 175),
    (3, 'outsideGroundMask', '地面候选掩膜外表面', '#bcaa8d', 140),
)
GROUND_ELEVATION_METADATA = dict(
    description='Calibrated candidate ground elevation. GConfirmed is NaN outside confirmed candidate ground. '
                'Legacy G also contains terrain estimates at unconfirmed locations.',
    units='ENU vertical metres', image='G.png', numericKey='GConfirmed', rawNumericKey='G',
    knownMask='groundKnown', domainMask='target', noData='NaN',
)
REVIEW_CLASSES = (
    (0,'existingGround','原已确认地面','#83aab2',130),
    (1,'outside','原掩膜外表面','#b6a78e',110),
    (2,'overhead','新增地面 · 俯拍交叉验证','#168d80',215),
    (3,'side','新增地面 · 两组斜视验证','#22a462',215),
    (4,'combined','新增地面 · 俯拍和斜视验证','#6ba830',215),
    (5,'above','测到了上方表面，下方地面待确认','#e4ad42',205),
    (6,'conflict','有高度记录，仍无法确认是地面','#9376ad',180),
    (7,'missing','可核对的地面高度记录不足','#838e98',180),
    (8,'registered','新增地面 · 双俯视验证并与地面连通','#2a9767',215),
)


def _class_image(classes, definitions, square):
    image = np.zeros(classes.shape+(4,), dtype=np.uint8)
    legend = []
    for identifier, key, label, color, alpha in definitions:
        selected = classes == identifier
        rgb = tuple(int(color[index:index+2], 16) for index in (1, 3, 5))
        image[selected] = (*rgb, alpha)
        legend.append(dict(id=identifier, key=key, label=label, color=color, alpha=alpha,
                           cells=int(selected.sum()), area=float(selected.sum()*square)))
    return image, legend


def _flyability_reasons(world, z, clearance, safe):
    """Explain the exact conservative F mask; never grant additional free cells.

    Causes can overlap. The displayed primary cause is own unknown H, boundary,
    unknown neighbour, local obstacle/body margin, then a neighbouring obstacle.
    The original bool F remains the navigation authority.
    """
    surface = np.asarray(world.surface)
    known = np.isfinite(surface)
    radius = int(np.ceil(clearance/world.resolution))
    near_unknown = maximum_filter(~known, size=2*radius+1, mode='constant', cval=False)
    yy, xx = np.indices(surface.shape)
    boundary = ((xx < radius) | (yy < radius) |
                (xx+radius >= world.w) | (yy+radius >= world.h))
    reason = np.full(surface.shape, 4, np.uint8)
    reason[known & (z <= surface)] = 2
    reason[known & (z > surface) & (z <= surface+clearance)] = 3
    reason[near_unknown] = 5
    reason[boundary] = 6
    reason[~known] = 0
    reason[safe] = 1
    return reason


def _atomic_json(path, value):
    temporary = path.with_suffix('.json.tmp')
    temporary.write_text(json.dumps(value, ensure_ascii=False, indent=2, allow_nan=False), encoding='utf-8')
    temporary.replace(path)


def _hash(path):
    digest = hashlib.sha256()
    with path.open('rb') as stream:
        for block in iter(lambda:stream.read(1024*1024), b''):
            digest.update(block)
    return digest.hexdigest()


def _image(path, rgba, bounds, resolution):
    # Arrays are south-to-north; images put their first row at the north edge.
    Image.fromarray(np.flipud(rgba), mode='RGBA').save(path)
    x, y, X, Y = bounds
    path.with_suffix('.pgw').write_text('\n'.join(map(str, [resolution, 0., 0., -resolution,
        x+resolution/2., Y-resolution/2.]))+'\n', encoding='ascii')


def _continuous(values, known, domain=None):
    selected = known if domain is None else known & domain
    finite = values[selected]
    limits = [float(np.min(finite)), float(np.max(finite))] if finite.size else [0., 0.]
    rgba = np.zeros(values.shape+(4,), dtype=np.uint8)
    present = np.ones_like(known) if domain is None else domain
    rgba[present & ~known] = [145, 153, 160, 175]
    fraction = np.clip((np.where(known, values, limits[0])-limits[0])/max(1e-9, limits[1]-limits[0]), 0., 1.)
    low, high = np.array([35., 137., 171.]), np.array([240., 177., 67.])
    rgba[selected, :3] = (low+(high-low)*fraction[selected, None]).astype(np.uint8)
    rgba[selected, 3] = 195
    return rgba, limits


def export_scene_maps(root, scene, *, atlas=None, world=None, heights=(20, 30, 50),
                      clearance=3., output_root=None):
    """Write native G/H/F and return an audited manifest; performs no AirSim RPC."""
    if scene not in SCENES:
        raise ValueError('Use Scene1 through Scene6')
    heights = list(dict.fromkeys(float(value) for value in heights))
    if not heights or not np.isfinite(heights).all() or min(heights) < 5 or max(heights) > 150:
        raise ValueError('Heights must be finite metres above the common datum, within 5..150')
    clearance = float(clearance)
    if not np.isfinite(clearance) or not .5 <= clearance <= 15:
        raise ValueError('Clearance must be within .5..15 metres')
    root = Path(root)
    if world is None:
        from .district import DistrictAtlas
        from .search_targets import scene_world
        atlas = atlas or DistrictAtlas(root)
        world = scene_world(atlas, scene)
    _validate_world(world)
    from .prediction_server import geometry_fingerprint, engine_fingerprint
    folder = (Path(output_root) if output_root else root/'coverage_runs/scene-maps')/scene
    folder.mkdir(parents=True, exist_ok=True)
    datum = float(np.median(world.ground[np.isfinite(world.ground)]))
    ground_known, obstacle_known = _known(world), np.isfinite(world.surface)
    labels = np.asarray(getattr(world, 'calibration_labels', np.zeros(world.surface.shape, np.uint8)), dtype=np.uint8)
    flyable = np.stack([_safe_mask(world, datum+height, clearance) for height in heights])
    reasons = np.stack([_flyability_reasons(world, datum+height, clearance, mask)
                        for height, mask in zip(heights, flyable)])
    ground_classes = np.full(world.surface.shape, 3, np.uint8)
    ground_classes[world.target & ground_known] = 1
    ground_classes[world.target & ~ground_known] = 2
    relative_known = ground_known & obstacle_known & (world.surface >= world.ground)
    relative_height = np.where(relative_known, world.surface-world.ground, np.nan)
    raster = dict(G=world.ground, GConfirmed=np.where(ground_classes == 1, world.ground, np.nan),
                  H=world.surface, groundKnown=ground_known,
                  obstacleKnown=obstacle_known, target=world.target, labels=labels,
                  GDomain=ground_classes, HRelative=relative_height, relativeHeightKnown=relative_known,
                  FReason=reasons,
                  F=flyable, heightAboveDatum=np.array(heights), altitudeENU=np.array(heights)+datum,
                  bounds=np.array(world.bounds), resolution=np.array(world.resolution),
                  groundDatum=np.array(datum), clearance=np.array(clearance),
                  rowOrder=np.array('south-to-north'), coordinateSystem=np.array('ENU_METERS'))
    raster.update({'F_'+format(height, 'g')+'m':mask for height,mask in zip(heights,flyable)})
    raster.update({'FReason_'+format(height, 'g')+'m':reason for height,reason in zip(heights,reasons)})
    if hasattr(world,'ground_verdict'):
        raster['GReview']=world.ground_verdict
        review_image,review_legend=_class_image(world.ground_verdict,REVIEW_CLASSES,world.resolution**2)
        _image(folder/'G-review.png',review_image,world.bounds,world.resolution)
    temporary = folder/'maps.npz.tmp'
    with temporary.open('wb') as stream:
        np.savez_compressed(stream, **raster)
    temporary.replace(folder/'maps.npz')
    g_image, g_range = _continuous(world.ground, ground_known, world.target)
    h_image, h_range = _continuous(world.surface, obstacle_known)
    _image(folder/'G.png', g_image, world.bounds, world.resolution)
    _image(folder/'H.png', h_image, world.bounds, world.resolution)
    g_domain, g_classes = _class_image(ground_classes, GROUND_CLASSES, world.resolution**2)
    _image(folder/'G-domain.png', g_domain, world.bounds, world.resolution)
    h_relative, h_relative_range = _continuous(relative_height, relative_known)
    _image(folder/'H-relative.png', h_relative, world.bounds, world.resolution)
    layers = []
    square = world.resolution**2
    for height, mask, reason in zip(heights, flyable, reasons):
        name = 'F-'+format(height, 'g')+'m.png'
        pixels, class_legend = _class_image(reason, FLYABILITY_CLASSES, square)
        _image(folder/name, pixels, world.bounds, world.resolution)
        layers.append(dict(heightAboveDatum=height, altitudeENU=datum+height,
                           freeCells=int(mask.sum()), freeArea=float(mask.sum()*square),
                           image=name, numericKey='F_'+format(height, 'g')+'m',
                           reasonKey='FReason_'+format(height, 'g')+'m', flyabilityClasses=class_legend))
    checks = verify_scene_maps(folder, world=world, require_confirmed_ground=True)
    manifest = dict(schema=2, scene=scene, status='complete', createdAt=time.time(),
        coordinateSystem='ENU_METERS', bounds=list(map(float,world.bounds)),
        width=world.w, height=world.h, resolution=float(world.resolution), nativeResolution=float(world.resolution),
        numericRowOrder='south-to-north', imageRowOrder='north-to-south',
        pixelCentreENU='E=xmin+(column+0.5)*resolution; N=ymin+(row+0.5)*resolution for NPZ',
        groundDatum=datum, clearance=clearance, heightReference='median finite ground datum; not per-cell AGL',
        sourceGeometryFingerprint=geometry_fingerprint(world), predictionEngineFingerprint=engine_fingerprint(),
        sourceMetadata=dict(world.metadata), numericFile='maps.npz', layers=layers,
        rasters=dict(G=dict(**GROUND_ELEVATION_METADATA, colorRange=g_range),
                     H=dict(description='Measured upper-surface elevation, not building-relative height',
                           units='ENU vertical metres', image='H.png', colorRange=h_range, knownMask='obstacleKnown'),
                     GDomain=dict(description='Candidate ground domain and calibration state; not observations',
                           units='class', image='G-domain.png', numericKey='GDomain', classes=g_classes),
                     HRelative=dict(description='Upper surface minus calibrated ground at same XY; unknown reference remains unknown',
                           units='metres above local calibrated ground', image='H-relative.png', numericKey='HRelative',
                           colorRange=h_relative_range, knownMask='relativeHeightKnown'),
                     F=dict(description='Fixed-height clearance mask from prediction._safe_mask', units='boolean'),
                     labels=dict(description='Geometric class, not semantic truth', values={'0':'unknown','1':'supported ground candidate','2':'raised/non-ground'})),
        area=dict(roi=float(world.w*world.h*square), candidateGround=float(world.target.sum()*square),
                  knownCandidateGround=float((world.target&ground_known).sum()*square),
                  unknownCandidateGround=float((world.target&~ground_known).sum()*square),
                  knownObstacle=float(obstacle_known.sum()*square), unknownObstacle=float((~obstacle_known).sum()*square)),
        checks=checks, actualObservedArea=0., predictionOnly=True,
        flyabilityReasonPriority=['unknownHeight','roiBoundary','unknownNeighbour','insideObstacle','verticalClearance','lateralClearance'],
        limitations=['Geometry retains native calibrated .5/1 m grid; high-resolution RGB is a separate source.',
                     'Unknown geometry stays unknown; finite inferred ground does not certify ground semantics.',
                     'H is a 2.5D upper-surface field and cannot represent every facade, underpass or tree understory.',
                     'F is a geometric prediction with clearance, not a flight clearance certificate or observed coverage.'])
    if 'GReview' in raster:
        manifest['rasters']['GReview']=dict(description='Survey ground adjudication by independent camera evidence',
            image='G-review.png',numericKey='GReview',units='class',classes=review_legend)
    manifest['files'] = {p.name:dict(bytes=p.stat().st_size, sha256=_hash(p))
                         for p in sorted(folder.iterdir()) if p.suffix in ('.png','.pgw','.npz')}
    manifest['geometryFingerprint'] = manifest['sourceGeometryFingerprint']
    _atomic_json(folder/'manifest.json', manifest)
    return manifest


def verify_scene_maps(folder, *, world=None, require_confirmed_ground=False):
    """Reload actual products and independently check geometry, masks and image orientation."""
    folder = Path(folder)
    manifest_file = folder/'manifest.json'
    if not require_confirmed_ground and manifest_file.is_file():
        manifest = json.loads(manifest_file.read_text(encoding='utf-8'))
        require_confirmed_ground |= manifest.get('rasters', {}).get('G', {}).get('numericKey') == 'GConfirmed'
    with np.load(folder/'maps.npz', allow_pickle=False) as data:
        ground, surface, known, h_known = data['G'], data['H'], data['groundKnown'], data['obstacleKnown']
        target, free = data['target'], data['F']
        bounds, resolution, clearance, datum = data['bounds'], float(data['resolution']), float(data['clearance']), float(data['groundDatum'])
        heights = data['heightAboveDatum']
        checks = dict(sharedNativeShape=ground.shape==surface.shape==known.shape==h_known.shape==target.shape==data['labels'].shape,
            boundsMatchGrid=bool(np.allclose(bounds[:2]+np.array(ground.shape[::-1])*resolution, bounds[2:])),
            obstacleKnownExact=bool(np.array_equal(h_known, np.isfinite(surface))),
            unknownNeverFlyable=bool(not (free & ~h_known).any()),
            altitudeReference=bool(np.allclose(data['altitudeENU'], heights+datum)),
            heightsMonotone=all(not (free[i]&~free[j]).any() for i,a in enumerate(heights) for j,b in enumerate(heights) if a<=b))
        if require_confirmed_ground or 'GConfirmed' in data:
            if 'GConfirmed' not in data:
                raise AssertionError('Map export is missing its declared GConfirmed elevation layer')
            calibrated = target & known
            checks['confirmedGroundElevationMatchesDomain'] = bool(
                np.isfinite(ground[calibrated]).all()
                and np.array_equal(data['GDomain'] == 1, calibrated)
                and np.array_equal(data['GConfirmed'], np.where(calibrated, ground, np.nan), equal_nan=True))
        radius = int(np.ceil(clearance/resolution))
        # Independent window audit at all safe cells, including scene boundaries.
        for layer, z in zip(free, data['altitudeENU']):
            for row, col in zip(*np.nonzero(layer)):
                if row<radius or col<radius or row+radius>=ground.shape[0] or col+radius>=ground.shape[1]:
                    raise AssertionError('Flyable mask violates the scene boundary clearance')
            # Maximum-filter recheck uses the same native safety definition but loaded arrays.
            from scipy.ndimage import maximum_filter
            maximum = maximum_filter(np.where(h_known, surface, np.inf), size=2*radius+1, mode='constant', cval=np.inf)
            if not np.array_equal(layer, np.isfinite(maximum)&(z>maximum+clearance)):
                raise AssertionError('Saved F does not match the native clearance calculation')
        checks['allSafetyMasksVerified'] = True
        if 'FReason' in data:
            reason = data['FReason']
            checks['reasonsPreserveSafetyMask'] = bool(np.array_equal(reason == 1, free))
            checks['reasonClassesExhaustive'] = bool(np.isin(reason, [item[0] for item in FLYABILITY_CLASSES]).all())
            checks['groundDomainPreservesDenominator'] = bool(np.array_equal(np.isin(data['GDomain'], [1,2]), target))
            checks['unknownRelativeHeightNotInvented'] = bool(np.array_equal(np.isfinite(data['HRelative']), data['relativeHeightKnown']))
        if 'GReview' in data:
            verdict=data['GReview']
            checks['reviewPreservesPendingGround']=bool(np.array_equal(np.isin(verdict,[5,6,7]),target&~known))
            ref,_=_class_image(verdict,REVIEW_CLASSES,resolution**2)
            with Image.open(folder/'G-review.png') as image:
                checks['reviewImageMatchesNativeCells']=bool(np.array_equal(np.asarray(image),np.flipud(ref)))
        if world is not None:
            checks['sourceArraysUnchanged'] = bool(np.array_equal(ground,world.ground,equal_nan=True) and np.array_equal(surface,world.surface,equal_nan=True)
                and np.array_equal(target,world.target) and np.array_equal(known,_known(world)))
        for height, layer in zip(heights, free):
            with Image.open(folder/('F-'+format(height,'g')+'m.png')) as image:
                pixels = np.array(image)
                if image.size != ground.shape[::-1] or not np.array_equal(np.all(pixels[:,:,:3]==[36,169,133],axis=2), np.flipud(layer)):
                    raise AssertionError('PNG orientation or free-space cells differ from NPZ')
                if 'FReason' in data:
                    expected, _ = _class_image(data['FReason_'+format(height,'g')+'m'], FLYABILITY_CLASSES, resolution**2)
                    if not np.array_equal(pixels, np.flipud(expected)):
                        raise AssertionError('PNG flyability reason colours differ from numeric classes')
        checks['northUpImagesVerified'] = True
        if not all(checks.values()):
            raise AssertionError('Map export verification failed: '+json.dumps(checks))
        return checks


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--root', type=Path, default=Path(__file__).resolve().parents[1])
    parser.add_argument('--scenes', nargs='+', choices=SCENES, default=list(SCENES))
    args = parser.parse_args()
    from .district import DistrictAtlas
    atlas = DistrictAtlas(args.root)
    for scene in args.scenes:
        result = export_scene_maps(args.root, scene, atlas=atlas)
        print(json.dumps(dict(scene=scene,status=result['status'],resolution=result['resolution'],
            shape=[result['height'],result['width']],area=result['area'],layers=result['layers'],checks=result['checks']),ensure_ascii=False),flush=True)


if __name__ == '__main__':
    main()

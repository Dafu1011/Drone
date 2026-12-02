"""Prepare native G/H/F, surveyed RGB and compatible previews without flying.

The catalog keeps geometry, imagery and prediction sampling resolutions separate.
Existing compatible previews retain their original budgets and camera parameters.
"""
import argparse
import json
import math
from pathlib import Path
import time

from .prediction_maps import SCENES, export_scene_maps
from .prediction_imagery import export_scene_imagery
from .prepare_scene_predictions import budget_argument, prepare as prepare_predictions
from .prediction_server import ROOT, PredictionManager, atomic_json, engine_fingerprint, optical_fingerprint


def _scenes(values):
    scenes = tuple(dict.fromkeys(values))
    if not scenes or any(scene not in SCENES for scene in scenes):
        raise ValueError('Choose one or more of Scene1 through Scene6')
    return scenes


def _relative(root, path):
    return Path(path).relative_to(root).as_posix()


def _same_bounds(first, second):
    return len(first) == len(second) == 4 and all(
        math.isclose(a, b, rel_tol=0., abs_tol=1e-6) for a, b in zip(first, second))


def write_catalog(root=ROOT, scenes=SCENES):
    """Index existing files only; no reconstruction, prediction jobs or RPCs."""
    root, scenes = Path(root), _scenes(scenes)
    entries = []
    current_engine = engine_fingerprint()
    manager = PredictionManager(root)
    for scene in scenes:
        folder = root/'coverage_runs'/'scene-maps'/scene
        map_path = folder/'manifest.json'
        image_folder = root/'coverage_runs'/'prediction-imagery'/scene
        image_metadata = image_folder/'metadata.json'
        maps = json.loads(map_path.read_text(encoding='utf-8'))
        imagery = json.loads(image_metadata.read_text(encoding='utf-8'))
        if maps.get('scene') != scene or imagery.get('scene') != scene:
            raise ValueError(scene+': asset metadata belongs to another Scene')
        if not _same_bounds(maps['bounds'], imagery['bounds']):
            raise ValueError(scene+': native maps and imagery bounds disagree')
        if imagery.get('missingPixels') != 0 or imagery.get('upsampled') is not False:
            raise ValueError(scene+': imagery must have complete native tile coverage without upsampling')
        numeric = folder/maps['numericFile']
        image = image_folder/'background.png'
        rasters = dict(G=folder/maps['rasters']['G']['image'], H=folder/maps['rasters']['H']['image'])
        rasters.update({key:folder/maps['rasters'][key]['image'] for key in ('GDomain','GReview','HRelative')
                        if key in maps['rasters']})
        rasters.update({Path(layer['image']).stem:folder/layer['image'] for layer in maps['layers']})
        for path in [numeric, image, *rasters.values()]:
            if not path.is_file():
                raise ValueError(scene+': missing asset '+str(path))

        latest = root/'coverage_runs'/'prediction'/(scene+'-latest.json')
        prediction = dict(status='not_built', latestPath=_relative(root, latest))
        if latest.is_file():
            job = json.loads(latest.read_text(encoding='utf-8'))
            result = job.get('result', {})
            layers = result.get('layers', [])
            checks = dict(completed=job.get('status') == 'complete',
                sceneMatches=job.get('scene') == scene,
                geometryMatches=result.get('geometryFingerprint') == maps['geometryFingerprint'],
                engineMatches=result.get('engineFingerprint') == current_engine,
                opticalEvidenceMatches=result.get('opticalFingerprint') == (
                    optical_fingerprint(manager.world(scene)) if maps.get('sourceMetadata', {}).get('groundReview') else None),
                threeHeights=[layer.get('height') for layer in layers] == [20., 30., 50.],
                predictionOnly=result.get('predictionOnly') is True and result.get('actualObservedArea') == 0)
            prediction.update(status='complete' if all(checks.values()) else 'stale', id=job.get('id'),
                checks=checks, geometryFingerprint=result.get('geometryFingerprint'),
                engineFingerprint=result.get('engineFingerprint'), opticalFingerprint=result.get('opticalFingerprint'),
                options=result.get('options'),
                nativeGeometryResolution=result.get('world', {}).get('resolution'),
                sampleResolution=result.get('effectiveCellSize'),
                displayResolution=result.get('displayGrid', {}).get('resolution'),
                candidateGroundArea=result.get('targetArea'), knownCandidateGroundArea=result.get('knownTargetArea'),
                layers=[dict(height=layer.get('height'), safeArea=layer.get('safeArea'),
                    candidateCount=layer.get('candidateCount'),
                    routeStatus=layer.get('route', {}).get('status'),
                    predictedArea=layer.get('route', {}).get('coveredArea'),
                    predictedCoverage=layer.get('route', {}).get('coverage')) for layer in layers])
            record = latest.parent/(str(job.get('id'))+'.json')
            prediction['recordPath'] = _relative(root, record) if record.is_file() else None

        entries.append(dict(scene=scene, bounds=maps['bounds'],
            maps=dict(manifestPath=_relative(root, map_path), dataPath=_relative(root, numeric),
                rasterPaths={key:_relative(root,path) for key,path in rasters.items()},
                resolution=maps['resolution'], width=maps['width'], height=maps['height'],
                numericRowOrder=maps['numericRowOrder'], imageRowOrder=maps['imageRowOrder'],
                geometryFingerprint=maps['geometryFingerprint'], groundDatum=maps['groundDatum'],
                schema=maps.get('schema', 1), rasterDescriptions=maps['rasters'],
                clearance=maps['clearance'], heightReference=maps['heightReference'],
                area=maps['area'], layers=maps['layers'], checks=maps['checks']),
            imagery=dict(metadataPath=_relative(root, image_metadata), imagePath=_relative(root, image),
                resolution=imagery['resolution'], pixelMeters=imagery['pixelMeters'],
                width=imagery['width'], height=imagery['height'], rowOrder=imagery['rowOrder'],
                upsampled=imagery['upsampled'], downsampled=imagery['downsampled'],
                missingPixels=imagery['missingPixels'], sourceSignature=imagery['sourceSignature'],
                sha256=imagery['sha256'], pngBytes=imagery['pngBytes'],
                meaning=imagery['imageryMeaning']), prediction=prediction))
        source=maps.get('sourceMetadata',{})
        if source.get('groundReview'):
            reviewed=root/'data'/'scene-ground-review'/source['groundMaskRevision']
            entries[-1]['groundReview']=source['groundReview']
            entries[-1]['imagery']['detail']=dict(**source['groundReview']['imagery'],
                imagePath=_relative(root,reviewed/(scene+'-2.5cm.png')),
                overviewPath=_relative(root,reviewed/(scene+'-preview.png')))

    catalog = dict(schema=1, status='complete' if all(
        entry['prediction']['status'] == 'complete' for entry in entries) else 'maps_ready',
        createdAt=time.time(), coordinateSystem='ENU_METERS', units='metres',
        pathBase='map-sidecar project root', expectedScenes=list(scenes), scenes=entries,
        predictionOnly=True, actualObservedArea=0.,
        limitations=[
            'RGB pixel size, native geometry resolution and prediction sampling are independent.',
            'F is a clearance mask, not observed coverage; RGB survey coverage is not semantic completeness.',
            'Predicted coverage uses candidate ground as denominator, not all 3D surfaces or confirmed target search.',
            'Retained previews may use different budgets and sampling; inspect each options field before comparison.',
            'This offline preparation does not connect to AirSim, fly, or add actual observation evidence.'])
    destination = root/'coverage_runs'/'scene-maps'/'catalog.json'
    atomic_json(destination, catalog)
    return catalog


def prepare(root=ROOT, scenes=SCENES, *, skip_predictions=False, budget=1800.):
    """Export three products with their original APIs, then write their catalog."""
    from .district import DistrictAtlas
    from .search_targets import scene_world
    root, scenes = Path(root), _scenes(scenes)
    atlas = DistrictAtlas(root)
    for scene in scenes:
        world = scene_world(atlas, scene)
        maps = export_scene_maps(root, scene, atlas=atlas, world=world)
        _, imagery = export_scene_imagery(root, atlas.atlas, scene, world.bounds, resolution=.1)
        print('%s: native G/H/F %.2f m; captured RGB %.2f m (%d x %d)' % (
            scene, maps['resolution'], imagery['resolution'], imagery['width'], imagery['height']), flush=True)
        review=world.metadata.get('groundReview')
        if review:
            hs=review['imagery']
            print('%s: measured detail %.3f m (%d x %d), %.3f%% valid, %.2f m2 newly confirmed ground' % (
                scene,hs['pixelSizeMeters'],hs['width'],hs['height'],100*hs['validFraction'],review['newlyVerifiedGroundArea']),flush=True)
    if not skip_predictions:
        prepare_predictions(root=root, scenes=scenes, budget=budget, force=False)
    return write_catalog(root, scenes)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--root', type=Path, default=ROOT)
    parser.add_argument('--scenes', nargs='+', choices=SCENES, default=list(SCENES))
    parser.add_argument('--skip-predictions', action='store_true', help='Only export maps/RGB; keep any existing predictions')
    parser.add_argument('--catalog-only', action='store_true', help='Only index already exported files')
    parser.add_argument('--budget', type=budget_argument, default=1800., help='Prediction seconds or unlimited for missing/stale previews')
    args = parser.parse_args()
    catalog = write_catalog(args.root, args.scenes) if args.catalog_only else prepare(
        args.root, args.scenes, skip_predictions=args.skip_predictions, budget=args.budget)
    print(json.dumps(dict(status=catalog['status'], scenes=[entry['scene'] for entry in catalog['scenes']],
        catalog=str(args.root/'coverage_runs'/'scene-maps'/'catalog.json'),
        predictionOnly=True, actualObservedArea=0.), ensure_ascii=False), flush=True)


if __name__ == '__main__':
    main()

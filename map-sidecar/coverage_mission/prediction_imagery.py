"""Scene crops of captured native RGB tiles, independent of prediction sampling.

This module performs no simulator calls and does not manufacture high-resolution
imagery by enlarging the display pyramid. Bounds use ENU; PNG rows run north down.
"""
import hashlib
import json
import math
from pathlib import Path
import re

import numpy as np
from PIL import Image

IMAGERY_SCHEMA = 1


def _intersection(a, b):
    c = [max(a[0], b[0]), max(a[1], b[1]), min(a[2], b[2]), min(a[3], b[3])]
    return c if c[0] < c[2] and c[1] < c[3] else None


def export_scene_imagery(root, manifest, scene, bounds, resolution=.1,
                         max_dimension=8192, max_pixels=32_000_000):
    """Return PNG path and auditable metadata, reusing a valid disk cache.

An incomplete native tile set is an error, never a silent low-res fallback.
Oversized exports are explicitly downsampled; all six current Scenes fit at
0.1 m/pixel. Ground/obstacle geometry retains its separate calibrated resolution.
"""
    if not re.fullmatch(r'Scene[1-6]', scene):
        raise ValueError('Native scene imagery requires Scene1..Scene6')
    bounds = list(map(float, bounds))
    if len(bounds) != 4 or not np.isfinite(bounds).all() or bounds[2] <= bounds[0] or bounds[3] <= bounds[1]:
        raise ValueError('Invalid imagery bounds')
    if not math.isfinite(resolution) or resolution <= 0 or max_dimension < 1 or max_pixels < 1:
        raise ValueError('Invalid imagery resolution or size limit')
    root = Path(root)
    version = manifest['version']
    tiles = []
    for tile in manifest['tiles']:
        if (tile.get('kind') != 'district-detail' or tile.get('status') != 'captured'
                or float(tile['resolution']) > resolution+1e-8):
            continue
        crop_bounds = _intersection(bounds, tile.get('coreBounds', tile['bounds']))
        if crop_bounds is None:
            continue
        path = root/'data'/'atlases'/version/(tile['id']+'-rgb.png')
        if not path.is_file():
            raise ValueError('Missing native RGB tile: '+tile['id'])
        stat = path.stat()
        tiles.append(dict(tile=tile, path=path, cropBounds=crop_bounds,
                          sizeBytes=stat.st_size, mtimeNs=stat.st_mtime_ns))
    if not tiles:
        raise ValueError('No captured native RGB tiles cover '+scene)
    tiles.sort(key=lambda item: (-float(item['tile']['resolution']), item['tile']['id']))
    dx, dy = bounds[2]-bounds[0], bounds[3]-bounds[1]
    effective = max(resolution, dx/max_dimension, dy/max_dimension, math.sqrt(dx*dy/max_pixels))
    width, height = max(1, int(math.floor(dx/effective+1e-7))), max(1, int(math.floor(dy/effective+1e-7)))
    pixel_size = [dx/width, dy/height]
    identity = dict(schema=IMAGERY_SCHEMA, scene=scene, bounds=bounds,
        atlasVersion=version, atlasFingerprint=manifest.get('fingerprint'),
        requestedResolution=resolution, width=width, height=height,
        tiles=[dict(id=t['tile']['id'], bounds=t['tile']['bounds'],
                    coreBounds=t['tile'].get('coreBounds'), cropBounds=t['cropBounds'],
                    resolution=t['tile']['resolution'], sizeBytes=t['sizeBytes'], mtimeNs=t['mtimeNs']) for t in tiles])
    signature = hashlib.sha256(json.dumps(identity, sort_keys=True, separators=(',', ':')).encode()).hexdigest()
    folder = root/'coverage_runs'/'prediction-imagery'/scene
    image_path, metadata_path = folder/'background.png', folder/'metadata.json'
    if image_path.is_file() and metadata_path.is_file():
        cached = json.loads(metadata_path.read_text(encoding='utf-8'))
        if cached.get('sourceSignature') == signature and image_path.stat().st_size == cached.get('pngBytes'):
            return image_path, cached
    output = Image.new('RGB', (width, height), (230, 236, 234))
    covered = np.zeros((height, width), dtype=bool)
    sources = []
    for item in tiles:
        tile = item['tile']
        a, b, A, B = tile['bounds']
        x, y, X, Y = item['cropBounds']
        left, top = round((x-bounds[0])/pixel_size[0]), round((bounds[3]-Y)/pixel_size[1])
        right, bottom = round((X-bounds[0])/pixel_size[0]), round((bounds[3]-y)/pixel_size[1])
        if right <= left or bottom <= top:
            continue
        with Image.open(item['path']) as source:
            actual_resolution = [(A-a)/source.width, (B-b)/source.height]
            if any(actual_resolution[i] > pixel_size[i]+1e-7 for i in (0, 1)):
                raise ValueError('Native RGB dimensions would require upsampling: '+tile['id'])
            crop = source.crop(((x-a)/actual_resolution[0], (B-Y)/actual_resolution[1],
                                (X-a)/actual_resolution[0], (B-y)/actual_resolution[1])).convert('RGB')
            size = (right-left, bottom-top)
            if crop.size != size:
                crop = crop.resize(size, Image.Resampling.LANCZOS)
            output.paste(crop, (left, top))
            sources.append(dict(id=tile['id'], sourcePixels=[source.width, source.height],
                sourcePixelMeters=actual_resolution, bounds=list(tile['bounds']),
                cropBounds=item['cropBounds'], destinationPixels=[left, top, right, bottom],
                source=str(item['path'].relative_to(root))))
        covered[top:bottom, left:right] = True
    missing = int(covered.size-np.count_nonzero(covered))
    if missing:
        raise ValueError('%s native RGB coverage has %d uncovered output pixels' % (scene, missing))
    folder.mkdir(parents=True, exist_ok=True)
    temporary = folder/'background.tmp.png'
    output.save(temporary, format='PNG', compress_level=4)
    temporary.replace(image_path)
    metadata = dict(schema=IMAGERY_SCHEMA, scene=scene, bounds=bounds, coordinateSystem='ENU_METERS',
        rowOrder='north-to-south', sourceAtlasVersion=version, sourceSignature=signature,
        requestedResolution=resolution, resolution=max(pixel_size), pixelMeters=pixel_size,
        width=width, height=height, sourceTileCount=len(sources), sourceTiles=sources,
        coveredPixels=int(covered.size), missingPixels=0, tileCoverageFraction=1.,
        downsampled=max(pixel_size)>resolution+1e-7, upsampled=False,
        imageryMeaning='Actual cropped native simulator RGB survey; tile coverage is not geometric/semantic completeness',
        geometryMeaning='Image pixel size does not change calibrated G/H geometry resolution',
        pngBytes=image_path.stat().st_size, sha256=hashlib.sha256(image_path.read_bytes()).hexdigest())
    temp_meta = folder/'metadata.tmp.json'
    temp_meta.write_text(json.dumps(metadata, ensure_ascii=False, allow_nan=False, indent=2), encoding='utf-8')
    temp_meta.replace(metadata_path)
    return image_path, metadata

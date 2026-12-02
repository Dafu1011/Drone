"""Read back the published scene maps, image files and route previews."""
import json
from pathlib import Path
import struct
import time

import numpy as np
from PIL import Image

from .district import atomic_json
from .prediction_maps import verify_scene_maps
from .prediction_server import PredictionManager, geometry_fingerprint, engine_fingerprint
from .scene_detail_survey import ROOT, SCENES
from .scene_ground_review import file_hash, PENDING_CODES


def verify(root=ROOT, *, prediction_folder=None, output=None):
    root=Path(root)
    base=root/'data'/'scene-ground-review'
    release=json.loads((base/'current.json').read_text('utf8'));folder=base/release['version']
    manager=PredictionManager(root);engine=engine_fingerprint();rows={}
    if prediction_folder is not None:
        manager.folder=Path(prediction_folder)
    for s in SCENES:
        item=release['scenes'][s];summary=item['review'];image=folder/(s+'-2.5cm.png')
        job=manager.latest(s);world=manager.world(s);numeric=folder/(s+'.npz')
        checks=verify_scene_maps(root/'coverage_runs'/'scene-maps'/s,world=world)
        checks['assetChecksums']=file_hash(image)==item['imageSha256'] and file_hash(numeric)==item['sha256']
        with image.open('rb') as f:header=f.read(26)
        checks['registeredRGBA']=header[:8]==b'\x89PNG\r\n\x1a\n' and header[25]==6 and struct.unpack('>II',header[16:24])==(
            summary['imagery']['width'],summary['imagery']['height'])
        if not checks['registeredRGBA']:raise ValueError(s+': invalid orthophoto header')
        previous_limit=Image.MAX_IMAGE_PIXELS
        try:
            # Only the already hashed and registered local export is opened at this limit.
            Image.MAX_IMAGE_PIXELS=max(previous_limit or 0,summary['imagery']['totalPixels'])
            with Image.open(image) as png:
                hist=png.getchannel('A').histogram()
                checks['validOpticalPixelCount']=bool(sum(hist)==summary['imagery']['totalPixels'] and
                    hist[255]==summary['imagery']['validPixels'] and sum(hist[1:255])==0)
        finally:Image.MAX_IMAGE_PIXELS=previous_limit
        with np.load(numeric) as a:
            before=a['previousLabels'];after=a['labels'];pending=(before==0);new=pending&(after==1);sq=world.resolution**2
            verdict=a['verdict'];errors=a['holdoutError']
            checks['allPendingAccountedFor']=bool(sq*pending.sum()==summary['testedArea']==summary['previousPendingArea'] and
                sq*new.sum()==summary['newlyVerifiedGroundArea'] and sq*(after==0).sum()==summary['remainingPendingArea'] and
                np.array_equal(after==0,np.isin(verdict,PENDING_CODES)) and np.array_equal(before==2,after==2))
            checks['independentDepthEvidence']=bool(np.isfinite(errors[new]).all() and (errors[new]<=.20001).all() and
                np.allclose(world.ground,a['ground'],equal_nan=True) and np.allclose(world.surface,a['top'],equal_nan=True))
            left,right=a['exteriorFit'],a['exteriorHoldout']
            comparisons=((2,a['overheadFit'],a['overheadHoldout']),(3,left,right),
                (4,np.where(np.isfinite(left),left,right),a['overheadFit']),
                (8,a['registeredPerspective'],a['registeredOrthographic']))
            checks['heightsReproducedFromCameras']=all(np.allclose(world.ground[verdict==code],first[verdict==code]) and
                np.allclose(errors[verdict==code],np.abs(first[verdict==code]-second[verdict==code]))
                for code,first,second in comparisons)
        result=job.get('result',{});cells=result.get('cells',[])
        checks['previewGeometry']=bool(job.get('status')=='complete' and result.get('geometryFingerprint')==geometry_fingerprint(world)
            and result.get('engineFingerprint')==engine and [l['height'] for l in result.get('layers',[])]==[20.,30.,50.])
        checks['previewAreas']=bool(result.get('actualObservedArea')==0 and result.get('targetArea')==summary['candidateArea']
            and sum(c['area'] for c in cells if c['known'])==summary['knownGroundArea']
            and sum(c['area'] for c in cells if not c['known'])==summary['remainingPendingArea'])
        if not all(checks.values()):raise ValueError(s+': '+str({k:v for k,v in checks.items() if not v}))
        rows[s]=dict(checks=checks,previewId=job['id'],**summary)
        print(s,'image, evidence, masks, three height layers and area denominators verified',flush=True)
    destination=Path(output) if output is not None else folder/'acceptance.json'
    atomic_json(destination,dict(version=release['version'],verifiedAt=time.time(),
        status='verified',scenes=rows,actualMissionFlight=False))


if __name__=='__main__':verify()

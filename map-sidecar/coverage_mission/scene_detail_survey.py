"""Acquire orthorectified 2.5 cm RGB and first-return heights on the survey simulator."""
import io
import json
import math
from pathlib import Path
import time

import numpy as np
from PIL import Image

from .district import atomic_json

ROOT = Path(__file__).resolve().parents[1]
GSD = .025
SCENES = tuple('Scene%d' % i for i in range(1, 7))


def tile_plan(regions):
    # Scene4/5 are contained by Scene6; retain the individual ROI when serving crops.
    result = []
    groups = [('south1', ['Scene1']), ('south2', ['Scene2']), ('south3', ['Scene3']),
              ('north', ['Scene4', 'Scene5', 'Scene6'])]
    for group, scenes in groups:
        bs = np.array([regions[s] for s in scenes])
        low, high = bs[:, :2].min(axis=0), bs[:, 2:].max(axis=0)
        xs, ys = [np.round(2*np.linspace(a, b, math.ceil((b-a)/64)+1))/2
                  for a, b in zip(low, high)]
        for j, (y, Y) in enumerate(zip(ys, ys[1:])):
            for i, (x, X) in enumerate(zip(xs, xs[1:])):
                result.append(dict(id=f'{group}-{i}-{j}', bounds=list(map(float, (x,y,X,Y))), scenes=scenes))
    return result


def overlap(a, b):
    return a[0]<b[2] and b[0]<a[2] and a[1]<b[3] and b[1]<a[3]


def detail_index(root, atlas):
    folder=Path(root)/'data'/'scene-detail-survey'/atlas['version']
    path=folder/'complete.json'
    if not path.is_file():return folder,{}
    index=json.loads(path.read_text('utf8'))
    if index['fingerprint']!=atlas['fingerprint'] or index['atlas']!=atlas['version']:
        raise ValueError('Detail survey identity mismatch')
    extra=folder/'ortho.json'
    if extra.is_file():
        registered=json.loads(extra.read_text('utf8'))
        if registered['fingerprint']!=index['fingerprint']:raise ValueError('Orthographic survey identity mismatch')
        index['orthographic']={t['id']:t for t in registered['tiles'] if t['accepted']}
    return folder,index


def detail_tile_path(folder,index,key):
    return folder/(key+('-rgb-final.png' if key in index.get('orthographic',{}) else '-rgba.png'))


def write_orthophoto(folder, index, scene, destination, overview_base=None):
    bounds=index['regions'][scene]
    x,y,X,Y=bounds
    output=Image.new('RGBA',(round((X-x)/GSD),round((Y-y)/GSD)))
    for t in index['tiles']:
        a,b,A,B=t['bounds']
        if scene not in t['scenes'] or not overlap(bounds,t['bounds']):continue
        left,bottom,right,top=max(x,a),max(y,b),min(X,A),min(Y,B)
        with Image.open(detail_tile_path(folder,index,t['id'])) as im:
            box=tuple(round(v/GSD) for v in (left-a,B-top,right-a,B-bottom))
            output.paste(im.crop(box),(round((left-x)/GSD),round((Y-top)/GSD)))
    histogram=output.getchannel('A').histogram()
    output.save(destination,format='PNG',compress_level=2)
    if overview_base is not None:
        with Image.open(overview_base) as base:
            if base.size!=(round((X-x)/.1),round((Y-y)/.1)):raise ValueError('Overview bounds mismatch')
            reduced=output.resize(base.size,Image.Resampling.BOX)
            preview=Image.alpha_composite(base.convert('RGBA'),reduced).convert('RGB')
            preview.save(destination.parent/(scene+'-preview.png'),compress_level=3)
    return histogram[255]


def orthorectify(depth, image, xyz, matrix, fov, bounds):
    rows, cols = depth.shape
    x,y,X,Y = bounds
    width, height = round((X-x)/GSD), round((Y-y)/GSD)
    zmap = np.full(width*height, -np.inf, np.float32)
    rgba = np.zeros((width*height, 4), np.uint8)
    f = cols/(2*math.tan(math.radians(fov/2)))
    u = (np.arange(cols)-(cols-1)/2)/f
    for start in range(0, rows, 96):
        end = min(start+96, rows)
        v = ((np.arange(start,end)-(rows-1)/2)/f)[:,None]
        d = depth[start:end]
        ok = np.isfinite(d) & (d>.1) & (d<5000)
        d = np.where(ok,d,0.)
        n,e,down = [xyz[k]+d*(matrix[k,0]+u*matrix[k,1]+v*matrix[k,2]) for k in range(3)]
        ix = np.floor((e-x)/GSD).astype(np.int32)
        iy = np.floor((Y-n)/GSD).astype(np.int32)
        take = ok & (ix>=0) & (ix<width) & (iy>=0) & (iy<height)
        ids = iy[take]*width+ix[take]
        top = -down[take].astype(np.float32)
        np.maximum.at(zmap,ids,top)
        win = top >= zmap[ids]
        rgba[ids[win],:3] = image[start:end][take][win]
        rgba[ids[win],3] = 255
    zmap[~np.isfinite(zmap)] = np.nan
    return zmap.reshape(height,width), rgba.reshape(height,width,4)


def run(root=ROOT):
    import fast_rpc  # enables the project's native MessagePack decoder
    import airsim
    from mapping import rotation
    from scene_identity import scene_identity
    from .district import DistrictAtlas
    from .search_targets import scene_world
    atlas = DistrictAtlas(root)
    worlds = {s:scene_world(atlas,s,apply_height_calibration=False) for s in SCENES}
    regions = {s:w.bounds for s,w in worlds.items()}
    plan = tile_plan(regions)
    c = airsim.VehicleClient(port=41454,timeout_value=120)
    settings = json.loads(c.getSettingsString())
    if settings.get('SimMode')!='ComputerVision' or settings.get('ApiServerPort')!=41454:
        raise RuntimeError('Expected the independent ComputerVision survey simulator')
    if scene_identity(c)!=atlas.atlas['fingerprint']:
        raise RuntimeError('Survey simulator does not match atlas')
    folder = Path(root)/'data'/'scene-detail-survey'/atlas.atlas['version']
    folder.mkdir(parents=True,exist_ok=True)
    pose0, fov0 = c.simGetVehiclePose(), float(c.simGetCameraInfo('0').fov)
    records = []
    try:
        for tile in plan:
            key = tile['id']
            meta = folder/(key+'.json')
            if meta.exists():
                old = json.loads(meta.read_text('utf8'))
                if (old.get('bounds') == tile['bounds'] and old.get('resolution') == GSD and
                    old.get('fingerprint') == atlas.atlas['fingerprint'] and
                    all((folder/(key+s)).is_file() for s in ('-rgba.png','-height.npz','-camera.png'))):
                    records.append(old)
                    continue
            x,y,X,Y = tile['bounds']
            high = 0.
            for name in tile['scenes']:
                w = worlds[name]
                if not overlap(tile['bounds'],w.bounds): continue
                lo=np.maximum(w.index([x-8,y-8]),0); hi=np.minimum(w.index([X+8,Y+8])+1,[w.w,w.h])
                cells=w.surface[lo[1]:hi[1],lo[0]:hi[0]]
                if np.isfinite(cells).any(): high=max(high,float(np.nanmax(cells)))
            altitude = max(145., high*3.8+85.)
            fov = math.degrees(2*math.atan(46./altitude))
            c.simSetCameraFov('0',fov)
            yaw = airsim.to_quaternion(-math.pi/2,0,0)
            position = [(y+Y)/2,(x+X)/2,-altitude]
            c.simSetVehiclePose(airsim.Pose(airsim.Vector3r(*position),yaw),True)
            time.sleep(.65)
            c.simGetImages([airsim.ImageRequest('0',0,False,True)])
            # GPU readbacks of two 4K render targets can straddle a simulation tick.
            # Hold the dedicated survey world still for both exposures.
            paused_before=c.simIsPause()
            c.simPause(True)
            try:
                paused=c.simIsPause()
                rgb, dep = c.simGetImages([airsim.ImageRequest('0',0,False,True),airsim.ImageRequest('0',1,True,False)])
            finally:
                c.simPause(paused_before)
            p,q = dep.camera_position,dep.camera_orientation
            xyz = np.array([p.x_val,p.y_val,p.z_val])
            rot = rotation([q.x_val,q.y_val,q.z_val,q.w_val])
            measured_fov = float(c.simGetCameraInfo('0').fov)
            pitch_pixel = 2*(-xyz[2]+2)*math.tan(math.radians(measured_fov/2))/dep.width
            rgb_origin=rgb.camera_position; rgb_q=rgb.camera_orientation
            if (np.linalg.norm(xyz-position)>1.1 or rot[2,0]<.9999 or
                np.linalg.norm(xyz-[rgb_origin.x_val,rgb_origin.y_val,rgb_origin.z_val])>.02 or
                not np.allclose(rot,rotation([rgb_q.x_val,rgb_q.y_val,rgb_q.z_val,rgb_q.w_val]),atol=1e-4) or
                min(rgb.time_stamp,dep.time_stamp)<=0 or (not paused and abs(int(rgb.time_stamp)-int(dep.time_stamp))>100_000_000) or
                abs(measured_fov-fov)>.03 or pitch_pixel>GSD or (dep.width,dep.height)!=(4096,4096)):
                raise RuntimeError(f'{key}: position={xyz.tolist()} expected={position}, rotation={rot[2,0]}, '
                                   f'FOV={measured_fov}/{fov}, GSD={pitch_pixel}, size={dep.width}x{dep.height}, '
                                   f'paused={paused}, stamp difference={int(rgb.time_stamp)-int(dep.time_stamp)} ns')
            raw=bytes(rgb.image_data_uint8)
            color=np.asarray(Image.open(io.BytesIO(raw)).convert('RGB'))
            if color.shape!=(4096,4096,3): raise RuntimeError(key+': RGB is not 4096 square')
            depth=np.asarray(dep.image_data_float,np.float32).reshape(dep.height,dep.width)
            del dep.image_data_float
            height,rgba=orthorectify(depth,color,xyz,rot,measured_fov,tile['bounds'])
            valid = np.isfinite(height)
            if not valid.any(): raise RuntimeError(key+': empty orthophoto')
            (folder/(key+'-camera.png')).write_bytes(raw)
            Image.fromarray(rgba).save(folder/(key+'-rgba.png'),compress_level=2)
            np.savez_compressed(folder/(key+'-height.npz'), height=height)
            row=dict(**tile,resolution=GSD,fingerprint=atlas.atlas['fingerprint'],sourcePixels=[4096,4096],
                     pixelMetersAtDatum=pitch_pixel, imagePixels=[height.shape[1],height.shape[0]],
                     validPixels=int(valid.sum()), totalPixels=valid.size, cameraNED=xyz.tolist(),
                     orientationXYZW=[q.x_val,q.y_val,q.z_val,q.w_val],hfov=measured_fov,
                     imageTimestamp=int(rgb.time_stamp),depthTimestamp=int(dep.time_stamp),frozenPair=paused)
            atomic_json(meta,row)
            records.append(row)
            print(f'{len(records)}/{len(plan)} {key}: {100*valid.mean():.2f}% depth-registered RGB',flush=True)
        atomic_json(folder/'complete.json',dict(schema=1,atlas=atlas.atlas['version'],
            fingerprint=atlas.atlas['fingerprint'],resolution=GSD,regions=regions,tiles=records,
            cameraMode='independent ComputerVision', missionCoverageCredited=False))
    finally:
        c.simSetVehiclePose(pose0,True)
        c.simSetCameraFov('0',fov0)


if __name__=='__main__':
    run()

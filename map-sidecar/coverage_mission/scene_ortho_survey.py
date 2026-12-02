"""Second independent, parallel-ray survey of the holes in perspective orthophotos."""
import io
import json
import math
import time

import cv2
import numpy as np
from PIL import Image

from .district import DistrictAtlas, atomic_json
from .scene_detail_survey import GSD, ROOT, detail_index


def crop_frame(frame,pixels,bounds,span):
    p=frame.camera_position
    x,y,X,Y=bounds
    east=x+(np.arange(round((X-x)/GSD))+.5)*GSD
    north=Y-(np.arange(round((Y-y)/GSD))+.5)*GSD
    col=np.floor((east-p.y_val+span/2)*frame.width/span).astype(int)
    row=np.floor((p.x_val+span/2-north)*frame.height/span).astype(int)
    if min(col.min(),row.min())<0 or col.max()>=frame.width or row.max()>=frame.height:
        raise ValueError('Orthographic image does not contain its requested ROI')
    return pixels[row[:,None],col]


def image_agreement(base,rgb):
    # Require independent RGB alignment; eliminate empty/featureless backgrounds.
    size=(max(32,base.shape[1]//8),max(32,base.shape[0]//8))
    mask=base[:,:,3].astype(np.float32)/255.
    weight=cv2.resize(mask,size,interpolation=cv2.INTER_AREA)
    selected=cv2.erode((weight>=.72).astype(np.uint8),np.ones((3,3),np.uint8)).astype(bool)
    def grey(im):
        measured=cv2.cvtColor(im,cv2.COLOR_RGB2GRAY).astype(np.float32)*mask
        x=cv2.resize(measured,size,interpolation=cv2.INTER_AREA)/np.maximum(weight,.01)
        return x-cv2.GaussianBlur(x,(0,0),2.)
    a,b=grey(base[:,:,:3])[selected],grey(rgb)[selected]
    if len(a)<32 or min(np.std(a),np.std(b))<.4:return None
    return float(np.corrcoef(a,b)[0,1])


def run(root=ROOT,retry=False):
    import fast_rpc
    import airsim
    from mapping import rotation
    from scene_identity import scene_identity
    atlas=DistrictAtlas(root);folder,index=detail_index(root,atlas.atlas)
    if not index:raise ValueError('The perspective survey is incomplete')
    c=airsim.VehicleClient(port=41456,timeout_value=100)
    settings=json.loads(c.getSettingsString())
    if settings.get('SimMode')!='ComputerVision' or settings.get('ApiServerPort')!=41456 or scene_identity(c)!=index['fingerprint']:
        raise ValueError('Expected independent orthographic survey for this atlas')
    config={k['ImageType']:k for k in settings['CameraDefaults']['CaptureSettings']}
    for typ in (0,1):
        if config[typ]['ProjectionMode']!='orthographic' or config[typ]['OrthoWidth']!=102.4:
            raise ValueError('Orthographic camera span mismatch')
    pose=c.simGetVehiclePose();results=[]
    try:
        for t in index['tiles']:
            key=t['id'];meta=folder/(key+'-ortho.json')
            if meta.is_file():
                old=json.loads(meta.read_text('utf8'))
                no_holes=t['validPixels']==t['totalPixels']
                if old['fingerprint']==index['fingerprint'] and (old['accepted'] or no_holes or not retry) and (folder/(key+'-rgb-final.png')).is_file():
                    results.append(old);continue
            with Image.open(folder/(key+'-rgba.png')) as im:base=np.asarray(im)
            with np.load(folder/(key+'-height.npz')) as f:original=f['height']
            x,y,X,Y=t['bounds'];height=max(75.,float(np.nanmax(original))+60.)
            position=[(y+Y)/2+(4. if retry else 0.),(x+X)/2+(6. if retry else 0.),-height-(12. if retry else 0.)]
            c.simSetVehiclePose(airsim.Pose(airsim.Vector3r(*position),airsim.to_quaternion(-math.pi/2,0,0)),True)
            time.sleep(.35)
            c.simGetImages([airsim.ImageRequest('0',0,False,True)])
            was=c.simIsPause();c.simPause(True)
            try:rgb,depth=c.simGetImages([airsim.ImageRequest('0',0,False,True),airsim.ImageRequest('0',1,True,False)])
            finally:c.simPause(was)
            for fr,d in ((rgb,4096),(depth,1024)):
                p,q=fr.camera_position,fr.camera_orientation
                M=rotation([q.x_val,q.y_val,q.z_val,q.w_val])
                if (fr.width!=d or fr.height!=d or np.linalg.norm(np.subtract([p.x_val,p.y_val,p.z_val],position))>.8 or
                    not np.allclose(M,np.array([[0.,0.,-1.],[0.,1.,0.],[1.,0.,0.]]),atol=.001)):
                    raise ValueError(key+': orthographic camera registration failed')
            image=crop_frame(rgb,np.asarray(Image.open(io.BytesIO(bytes(rgb.image_data_uint8))).convert('RGB')),t['bounds'],102.4)
            ds=np.asarray(depth.image_data_float,np.float32).reshape(depth.height,depth.width)
            hmap=crop_frame(depth,-depth.camera_position.z_val-ds,t['bounds'],102.4)
            valid=np.isfinite(hmap)&(hmap>=-3.)&(hmap<height-1.)
            comparison=(base[:,:,3]>0)&valid
            agreement=float(np.count_nonzero(comparison&(np.abs(hmap-original)<=1.))/max(1,np.count_nonzero(base[:,:,3])))
            correlation=image_agreement(base,image)
            trusted=agreement>=.78 and (correlation is not None and correlation>=.22)
            criterion='independent first-return heights and aligned optical features'
            if retry and not trusted and correlation is None and agreement>=.94:
                # Flat-colour roofs have too little texture for correlation.
                # Check actual RGB against the original perspective exposure and
                # require a neighbouring textured tile to independently anchor registration.
                aa=base[::8,::8,:3].astype(np.int16);bb=image[::8,::8].astype(np.int16)
                common=comparison[::8,::8]
                errors=np.abs(aa-bb).max(axis=2)[common]
                neighbours=[]
                for n in index['tiles']:
                    if n['id']==key or n['scenes']!=t['scenes']:continue
                    a,b,A,B=n['bounds']
                    if not ((x==A or X==a) and min(Y,B)>max(y,b) or (y==B or Y==b) and min(X,A)>max(x,a)):continue
                    fn=folder/(n['id']+'-ortho.json')
                    if fn.is_file():neighbours.append(json.loads(fn.read_text('utf8')))
                trusted=bool(len(errors)>=1024 and np.percentile(errors,90)<=16 and
                             any(n['accepted'] and (n['rgbAgreement'] or 0)>.35 for n in neighbours))
                if trusted:criterion='shifted recapture, depth, matching uniform colours and a registered adjacent tile'
            use=(base[:,:,3]==0)&valid if trusted else np.zeros(original.shape,bool)
            extra=np.zeros(base.shape,np.uint8);extra[use,:3]=image[use];extra[use,3]=255
            Image.fromarray(extra).save(folder/(key+'-extra.png'),compress_level=2)
            merged=Image.alpha_composite(Image.fromarray(base),Image.fromarray(extra))
            merged.save(folder/(key+'-rgb-final.png'),compress_level=2)
            # Keep the native 10 cm orthographic heights, with their own bounds. They are not 2.5 cm depth measurements.
            np.savez_compressed(folder/(key+'-ortho-depth.npz'),depth=ds,
                                cameraNED=np.array([depth.camera_position.x_val,depth.camera_position.y_val,depth.camera_position.z_val]),span=102.4)
            row=dict(id=key,fingerprint=index['fingerprint'],stamp=int(rgb.time_stamp),depthStamp=int(depth.time_stamp),
                depthAgreement=agreement,rgbAgreement=correlation,accepted=trusted,additionalPixels=int(use.sum()),
                rgbPixelMeters=.025,depthPixelMeters=.1,cameraNED=position,criterion=criterion)
            atomic_json(meta,row);results.append(row)
            print(f'{len(results)}/{len(index["tiles"])} {key}: geometry={agreement:.3f}, RGB={correlation}, added={int(use.sum())}',flush=True)
        atomic_json(folder/'ortho.json',dict(fingerprint=index['fingerprint'],tiles=results))
    finally:c.simSetVehiclePose(pose,True)


if __name__=='__main__':
    import argparse
    parser=argparse.ArgumentParser()
    parser.add_argument('--retry',action='store_true',help='Recapture rejected tiles from a shifted camera')
    run(retry=parser.parse_args().retry)

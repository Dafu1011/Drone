import json,math
from pathlib import Path
from PIL import Image

def previews(folder):
    folder=Path(folder);m=json.loads((folder/'manifest.json').read_text(encoding='utf8'));tiles=[t for t in m['tiles'] if t.get('status')=='captured'];files=[]
    for scope in ['full','city']:
        chosen=tiles if scope=='full' else [t for t in tiles if t['level']>0]
        if not chosen:continue
        b=m['bounds'] if scope=='full' else [min(t['bounds'][0] for t in chosen),min(t['bounds'][1] for t in chosen),max(t['bounds'][2] for t in chosen),max(t['bounds'][3] for t in chosen)]
        r=32 if scope=='full' else max(.5,min(t['resolution'] for t in chosen))
        for layer in ['rgb','height','difficulty']:
            canvas=Image.new('RGBA',(math.ceil((b[2]-b[0])/r),math.ceil((b[3]-b[1])/r)),(224,231,230,255))
            for t in sorted(tiles,key=lambda t:t['level']):
                x,y,X,Y=t['bounds']
                if X<b[0] or x>b[2] or Y<b[1] or y>b[3]:continue
                image=Image.open(folder/(t['id']+'-'+layer+'.png')).convert('RGBA')
                # Clip before resizing: avoid expanding an 8 km overview tile outside the city.
                cx,cy,cX,cY=max(x,b[0]),max(y,b[1]),min(X,b[2]),min(Y,b[3])
                if cX<=cx or cY<=cy:continue
                iw,ih=image.size
                image=image.crop((round((cx-x)/(X-x)*iw),round((Y-cY)/(Y-y)*ih),round((cX-x)/(X-x)*iw),round((Y-cy)/(Y-y)*ih)))
                image=image.resize((max(1,round((cX-cx)/r)),max(1,round((cY-cy)/r))),Image.Resampling.NEAREST)
                canvas.paste(image,(round((cx-b[0])/r),round((b[3]-cY)/r)),image)
            path=folder/(scope+'-'+layer+'.png');canvas.convert('RGB').save(path);files.append(path)
    return files
if __name__=='__main__':
    root=Path(__file__).parent/'data';m=json.loads((root/'atlas-current.json').read_text(encoding='utf8'));print(previews(root/'atlases'/m['version']))

"""Incremental display pyramid derived only from the newly captured full-resolution map."""
import math,os,time
from PIL import Image

def save_png(path,image):
    tmp=path.with_suffix('.png.tmp');image.save(tmp,format='PNG');os.replace(tmp,path)

def update_pyramid(folder,world_bounds,tile,rasters):
    origin_x,origin_y=world_bounds[:2];x0,y0,x1,y1=tile['bounds'];updated=[];stamp=tile['capturedAt']
    for r in [2,8,32,128]:
        span=512*r
        for ix in range(math.floor((x0-origin_x)/span),math.ceil((x1-origin_x)/span)):
            for iy in range(math.floor((y0-origin_y)/span),math.ceil((y1-origin_y)/span)):
                bx,by=origin_x+ix*span,origin_y+iy*span;bX,bY=min(bx+span,world_bounds[2]),min(by+span,world_bounds[3]);cx,cy,cX,cY=max(bx,x0),max(by,y0),min(bX,x1),min(bY,y1)
                if cX<=cx or cY<=cy:continue
                ident=f'pyramid-{r}-{ix}-{iy}';W,H=math.ceil((bX-bx)/r),math.ceil((bY-by)/r)
                for layer,arr in rasters.items():
                    source=Image.fromarray(arr);w,h=source.size
                    source=source.crop((round((cx-x0)/(x1-x0)*w),round((y1-cY)/(y1-y0)*h),round((cX-x0)/(x1-x0)*w),round((y1-cy)/(y1-y0)*h)))
                    source=source.resize((max(1,round((cX-cx)/r)),max(1,round((cY-cy)/r))),Image.Resampling.NEAREST)
                    path=folder/(ident+'-'+layer+'.png')
                    canvas=Image.open(path).convert('RGBA') if path.exists() else Image.new('RGBA',(W,H))
                    canvas.paste(source,(round((cx-bx)/r),round((bY-cY)/r)),source);save_png(path,canvas)
                updated.append({'id':ident,'bounds':[bx,by,bX,bY],'resolution':r,'level':4,'kind':'pyramid','status':'captured','revision':stamp,'derivedFromResolution':.5})
    return updated

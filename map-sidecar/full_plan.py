"""Full-envelope 0.5 m survey plan; core rectangles form an exact, non-overlapping partition."""
import math

def full_plan(bounds,focus=(-4000,6000)):
    x0,y0,x1,y1=bounds;tiles=[]
    for x in range(int(x0),int(x1),800):
        for y in range(int(y0),int(y1),800):
            core=[x,y,min(x+800,x1),min(y+800,y1)]
            tiles.append({'id':f'full-{x}-{y}','coreBounds':core,'bounds':[max(x0,x-100),max(y0,y-100),min(x1,x+900),min(y1,y+900)],'resolution':.5,'altitude':1000,'level':4,'kind':'full-survey'})
    return sorted(tiles,key=lambda t:(((t['coreBounds'][0]+t['coreBounds'][2])/2-focus[0])**2+((t['coreBounds'][1]+t['coreBounds'][3])/2-focus[1])**2))

def coverage(tiles,bounds):
    completed=[t for t in tiles if t.get('kind')=='full-survey' and t.get('status')=='captured'];area=(bounds[2]-bounds[0])*(bounds[3]-bounds[1]);surveyed=valid=0
    for t in completed:
        b=t['coreBounds'];a=(b[2]-b[0])*(b[3]-b[1]);surveyed+=a;valid+=a*t.get('coreValidFraction',0)
    return {'done':len(completed),'total':math.ceil((bounds[2]-bounds[0])/800)*math.ceil((bounds[3]-bounds[1])/800),'targetResolution':.5,'surveyedAreaM2':surveyed,'totalAreaM2':area,'surveyedPercent':100*surveyed/area,'measuredValidPercent':100*valid/area,'validCoverageMethod':'valid cells in each core first-view raster; adjacent overlapping samples may provide additional observations'}

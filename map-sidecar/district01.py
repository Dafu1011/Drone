"""User-defined geographic district 01, in original AirSim coordinates."""
REGION={'id':'District01','name':'01 核心南区','nedBounds':[4900,-6100,7000,-2900],
        'bounds':[-6100,4900,-2900,7000],'color':'#ff725e',
        'boundaryMeaning':'user-defined geographic district; not a search coverage mask'}

def district_plan():
    tiles=[]
    for x in range(-6100,-2900,200):
        for y in range(4900,7000,200):
            core=[x,y,min(x+200,-2900),min(y+200,7000)]
            tiles.append({'id':f'district01-{x}-{y}',
                'bounds':[x-20,y-20,core[2]+20,core[3]+20],
                'coreBounds':core,'region':'District01','resolution':.1,
                'altitude':1500,'level':6,'kind':'district-detail'})
    return tiles

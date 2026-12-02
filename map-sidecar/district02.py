"""District 02: core north, original NED X 7000..12100, Y -6100..-2900."""
REGION={'id':'District02','name':'02 核心北区','nedBounds':[7000,-6100,12100,-2900],
        'bounds':[-6100,7000,-2900,12100],'color':'#ffb343',
        'boundaryMeaning':'user-defined geographic district; not a search coverage mask'}

def district_plan():
    tiles=[]
    for x in range(-6100,-2900,200):
        for y in range(7000,12100,200):
            core=[x,y,min(x+200,-2900),min(y+200,12100)]
            tiles.append({'id':f'district02-{x}-{y}',
                'bounds':[x-20,y-20,core[2]+20,core[3]+20],
                'coreBounds':core,'region':'District02','resolution':.1,
                'altitude':1500,'level':6,'kind':'district-detail'})
    return tiles

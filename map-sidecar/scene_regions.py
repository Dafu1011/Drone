import math
REGIONS=[
 {'id':'Scene1','nedBounds':[6332.23,-4224.60,6430.70,-4105.68],'zRange':[-13.77,.02],'color':'#ffb722'},
 {'id':'Scene2','nedBounds':[6710,-5410,6780,-5250],'zRange':[-10,.03],'color':'#00c7df'},
 {'id':'Scene3','nedBounds':[5918.42,-3873.92,6256,-3513.54],'zRange':[-134.58,-14.61],'color':'#ff664c'},
 {'id':'Scene4','nedBounds':[7690.95,-3708.40,7848.07,-3507],'zRange':[-6.41,-.27],'color':'#279dff'},
 {'id':'Scene5','nedBounds':[7501.41,-3575.92,7676.11,-3527.44],'zRange':[-5.64,-1.25],'color':'#4ee56a'},
 {'id':'Scene6','nedBounds':[7501.41,-3708.40,7848.07,-3507],'zRange':[-6.41,-.27],'color':'#ec56e9'},
]
for r in REGIONS:
 n,e,N,E=r['nedBounds'];r['bounds']=[e,n,E,N];r['boundaryMeaning']='task start/goal bounding rectangle from user reference, not semantic area or verified search mask'

def scene_plan():
 tiles=[]
 for region in REGIONS:
  if region['id'] in ['Scene4','Scene5']:continue # Both lie in Scene6's enclosing rectangle.
  x0,y0,x1,y1=region['bounds'];x0,y0=math.floor(x0),math.floor(y0);x1,y1=math.ceil(x1),math.ceil(y1)
  for x in range(x0,x1,200):
   for y in range(y0,y1,200):
    core=[x,y,min(x+200,x1),min(y+200,y1)]
    tiles.append({'id':f"scene-{region['id'].lower()}-{x}-{y}",'bounds':[x-20,y-20,min(x+200,x1)+20,min(y+200,y1)+20],'coreBounds':core,'region':region['id'],'resolution':.1,'altitude':1500,'level':5,'kind':'scene-detail'})
 return tiles

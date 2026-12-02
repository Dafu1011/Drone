import {coverageColor,paintScannedBoundary,paintCurrentOcclusion,heightSummaryStates} from './coverage-display.mjs';
export {activityBounds,coverageCaption,searchReasons} from './coverage-display.mjs';
let key='',bitmap=null;
export function paintSearchCoverage(ctx,data,xy){
 const world=data.world;
 data.states=heightSummaryStates(world,data);
 if(key!==data.id+':'+data.updatedAt){
  key=data.id+':'+data.updatedAt;bitmap=document.createElement('canvas');bitmap.width=world.width;bitmap.height=world.height;
  const g=bitmap.getContext('2d'),im=g.createImageData(world.width,world.height);
  for(let i=0;i<data.states.length;i++){
   const j=((world.height-1-Math.floor(i/world.width))*world.width+i%world.width)*4;
   // District fine coverage must not paint entire coarse cells as scanned.
   im.data.set(coverageColor(data.fineCells&&data.states[i]===2?1:data.states[i]),j);
  }g.putImageData(im,0,0);
 }
 const b=world.bounds,[x,y]=xy([b[0],b[3]]),[X,Y]=xy([b[2],b[1]]);
 ctx.save();ctx.imageSmoothingEnabled=false;ctx.drawImage(bitmap,x,y,X-x,Y-y);
 if(data.fineCells){const r=data.fineResolution,b=data.fineBounds,w=Math.round((b[2]-b[0])/r);ctx.fillStyle='#00a66fd2';
  for(const id of data.fineCells){const col=id%w,row=Math.floor(id/w),p=xy([b[0]+col*r,b[1]+(row+1)*r]),q=xy([b[0]+(col+1)*r,b[1]+row*r]);ctx.fillRect(p[0],p[1],q[0]-p[0],q[1]-p[1]);}}
 paintCurrentOcclusion(ctx,world,data,xy);paintScannedBoundary(ctx,world,data,xy);ctx.strokeStyle='#bf831c';ctx.lineWidth=1.5;ctx.strokeRect(x,y,X-x,Y-y);ctx.restore();
}

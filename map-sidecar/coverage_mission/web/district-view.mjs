export class DistrictView {
 constructor(redraw){this.redraw=redraw;this.meta=null;this.images=new Map();this.fine=new Map();this.seen=new Set();this.mission=null;this.finest=null;}
 async load(){if(!this.meta){const r=await fetch('/api/coverage/district-map');if(!r.ok)throw Error('南区超清瓦片未准备好');this.meta=await r.json();}this.redraw();return this.meta;}
 image(t,layer){const k=t.id+'/'+layer;if(this.images.has(k)){const v=this.images.get(k);this.images.delete(k);this.images.set(k,v);return v;}
  const im=new Image();im.onload=()=>this.redraw();im.onerror=()=>this.images.delete(k);im.src='/api/coverage/district-tile?id='+encodeURIComponent(t.id)+'&layer='+layer;this.images.set(k,im);
  let pixels=0;for(const v of this.images.values())pixels+=(v.naturalWidth||240)*(v.naturalHeight||240);while(this.images.size>512||pixels>100000000){const key=this.images.keys().next().value;if(key===k)break;const old=this.images.get(key);pixels-=(old.naturalWidth||240)*(old.naturalHeight||240);this.images.delete(key);}return im;
 }
 paint(ctx,view,xy,layer){if(!this.meta)return false;const span=view[2]-view[0],native=span<350,kind=native?'district-detail':span<1100?'display-detail':'district-overview';
  const tiles=this.meta.tiles.filter(t=>t.bounds[2]>view[0]&&t.bounds[0]<view[2]&&t.bounds[3]>view[1]&&t.bounds[1]<view[3]);
  const sceneDetail=span<Math.max(65,ctx.canvas.width/8)&&!['height','difficulty','semantic'].includes(layer);
  const selected=tiles.filter(t=>t.kind==='district-overview'||t.kind===kind||(sceneDetail&&t.kind==='scene-detail-rgb')).sort((a,b)=>b.resolution-a.resolution);this.finest=null;
  for(const t of selected){const l=layer==='height'?'height':layer==='difficulty'?'difficulty':'rgb',im=this.image(t,l);if(!im.complete||!im.naturalWidth)continue;
   const [x,y]=xy([t.bounds[0],t.bounds[3]]),[X,Y]=xy([t.bounds[2],t.bounds[1]]),core=t.coreBounds||t.bounds,[cx,cy]=xy([core[0],core[3]]),[cX,cY]=xy([core[2],core[1]]);
   ctx.save();ctx.beginPath();ctx.rect(cx,cy,cX-cx,cY-cy);ctx.clip();ctx.imageSmoothingEnabled=(X-x)<im.naturalWidth;ctx.imageSmoothingQuality='high';ctx.drawImage(im,x,y,X-x,Y-y);
   if(t.region==='District01'&&['semantic','coverage'].includes(layer)){const mask=this.image(t,layer==='semantic'?'mask':'unknown');if(mask.complete&&mask.naturalWidth){ctx.imageSmoothingEnabled=false;ctx.drawImage(mask,x,y,X-x,Y-y);}}
   ctx.restore();this.finest=Math.min(this.finest??Infinity,t.resolution);
  }return true;
 }
 paintRegions(ctx,xy,active,activeBounds){if(!this.meta)return;for(const r of this.meta.regions){const b=r.id===active&&activeBounds?activeBounds:r.bounds,[x,y]=xy([b[0],b[3]]),[X,Y]=xy([b[2],b[1]]);ctx.save();ctx.strokeStyle=r.color||'#238c83';ctx.lineWidth=r.id===active?2.5:1.5;ctx.setLineDash(r.id.startsWith('Scene')?[]:[7,4]);ctx.strokeRect(x,y,X-x,Y-y);ctx.setLineDash([]);const northIndex=['Scene4','Scene5','Scene6'].indexOf(r.id),label=r.id==='District01'?'01 核心南区':r.id,lx=x+4,ly=y-7+(northIndex<0?0:northIndex*16);ctx.font='bold 12px Segoe UI';const tw=ctx.measureText(label).width;ctx.fillStyle='#ffffffee';ctx.fillRect(lx-3,ly-12,tw+6,16);ctx.fillStyle=r.color||'#238c83';ctx.textAlign='left';ctx.fillText(label,lx,ly);ctx.restore();}}
 paintFine(ctx,state,xy){if(!state.fineCells)return;if(this.mission!==state.id||state.fineCells.length<this.seen.size){this.mission=state.id;this.fine.clear();this.seen.clear();}
  const r=state.fineResolution,b=state.fineBounds,width=Math.round((b[2]-b[0])/r),size=400;
  for(const id of state.fineCells){if(this.seen.has(id))continue;this.seen.add(id);const col=id%width,row=Math.floor(id/width),tx=Math.floor(col/size),ty=Math.floor(row/size),key=tx+','+ty;
   if(!this.fine.has(key)){const c=document.createElement('canvas');c.width=size;c.height=size;this.fine.set(key,{c,tx,ty});}const item=this.fine.get(key),g=item.c.getContext('2d');g.fillStyle='#08aa78aa';g.fillRect(col%size,size-1-row%size,1,1);
  }
  ctx.imageSmoothingEnabled=false;for(const {c,tx,ty} of this.fine.values()){const [x,y]=xy([b[0]+tx*size*r,b[1]+(ty+1)*size*r]),[X,Y]=xy([b[0]+(tx+1)*size*r,b[1]+ty*size*r]);ctx.drawImage(c,x,y,X-x,Y-y);}
 }
 paintCurrent(ctx,state,xy,blocked,visible){if(!state.fineBounds)return;const b=state.fineBounds,r=state.fineResolution,w=Math.round((b[2]-b[0])/r),current=new Set(state.fineVisible||[]);
  if(blocked){ctx.fillStyle='#e9b94d77';for(const id of state.fineBlocked||[]){if(this.seen.has(id)&&!state.surfaceCoverage)continue;const c=id%w,row=Math.floor(id/w),[x,y]=xy([b[0]+c*r,b[1]+(row+1)*r]),[X,Y]=xy([b[0]+(c+1)*r,b[1]+row*r]);ctx.fillRect(x,y,X-x,Y-y);}}
  if(visible){ctx.beginPath();ctx.strokeStyle='#00c893';ctx.lineWidth=1;for(const id of current){const c=id%w,row=Math.floor(id/w),[x,y]=xy([b[0]+c*r,b[1]+(row+1)*r]),[X,Y]=xy([b[0]+(c+1)*r,b[1]+row*r]);if(!current.has(id+w)){ctx.moveTo(x,y);ctx.lineTo(X,y);}if(!current.has(id-w)){ctx.moveTo(x,Y);ctx.lineTo(X,Y);}if(!current.has(id-1)){ctx.moveTo(x,y);ctx.lineTo(x,Y);}if(!current.has(id+1)){ctx.moveTo(X,y);ctx.lineTo(X,Y);}}ctx.stroke();}
 }
}

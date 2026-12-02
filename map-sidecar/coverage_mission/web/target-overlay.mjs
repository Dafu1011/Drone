// Presentation-only reference marker. Never attached to search state or routes.
export function taskIdentity(state){
 const t=state?.search?.task;
 return t&&/^[1-9][0-9]*$/.test(String(t.id))&&/^Scene[1-9][0-9]*$/.test(t.region||'')?{id:String(t.id),region:t.region}:null;
}
export function matchingAnnotation(state,annotation){
 const t=taskIdentity(state);
 return t&&annotation?.displayOnly===true&&annotation.taskId===t.id&&annotation.region===t.region&&Array.isArray(annotation.pointENU)&&annotation.pointENU.length===3&&annotation.pointENU.every(Number.isFinite)?annotation:null;
}
export function targetDiagnostics(world,state,annotation){
 if(!matchingAnnotation(state,annotation)||!world)return null;
 const p=annotation.pointENU,b=world.bounds,r=world.resolution,x=Math.floor((p[0]-b[0])/r),y=Math.floor((p[1]-b[1])/r);
 const inside=x>=0&&y>=0&&x<world.width&&y<world.height;
 const end=Math.min(state.metrics?.elapsed??Infinity,state.search?.stoppedAt??Infinity);
 let horizontal=Infinity,closest=null;
 for(const point of state.trail||[]){if((point[3]??0)>end)continue;const d=Math.hypot(point[0]-p[0],point[1]-p[1]);if(d<horizontal){horizontal=d;closest=point;}}
 const s=state.surfaceCoverage,has3d=s?.version===2&&Array.isArray(s.voxelKeys);
 let nearest=Infinity,nearby=0;
 if(has3d){const size=s.voxelWidth*s.voxelHeight,v=s.voxelResolution;
  for(const key of s.voxelKeys){const z=Math.floor(key/size),id=key-z*size,dx=b[0]+(id%s.voxelWidth+.5)*v-p[0],dy=b[1]+(Math.floor(id/s.voxelWidth)+.5)*v-p[1],dz=(z+.5)*s.verticalResolution-p[2],d=dx*dx+dy*dy+dz*dz;
   nearest=Math.min(nearest,d);if(d<=1)nearby++;
  }
 }
 return {insideROI:inside,columnState:inside?state.states?.[y*world.width+x]:null,has3dEvidence:has3d,
         nearestObservedMetres:Number.isFinite(nearest)?Math.sqrt(nearest):null,nearbyVoxels:has3d?nearby:null,
         closestSearchHorizontalMetres:Number.isFinite(horizontal)?horizontal:null,closestSearchPose:closest,
         confirmed:state.search?.outcome==='found',geometryCoverage:state.metrics?.coverage};
}
export function paintTargetAnnotation(ctx,annotation,xy){
 if(!annotation)return;const [x,y]=xy(annotation.pointENU);if(!Number.isFinite(x)||!Number.isFinite(y))return;
 ctx.save();ctx.strokeStyle='white';ctx.lineWidth=5;ctx.beginPath();ctx.arc(x,y,8,0,Math.PI*2);ctx.stroke();
 ctx.strokeStyle='#b31cbd';ctx.lineWidth=2.5;ctx.stroke();ctx.beginPath();ctx.moveTo(x-12,y);ctx.lineTo(x+12,y);ctx.moveTo(x,y-12);ctx.lineTo(x,y+12);ctx.stroke();
 ctx.beginPath();ctx.moveTo(x,y-9);ctx.lineTo(x+13,y-27);ctx.stroke();
 ctx.font='bold 12px Segoe UI,Microsoft YaHei,sans-serif';ctx.textAlign='left';ctx.textBaseline='middle';
 const label=`数据集目标 #${annotation.taskId}`,width=ctx.measureText(label).width;
 ctx.fillStyle='#fff7fe';ctx.fillRect(x+10,y-41,width+14,24);ctx.strokeStyle='#b31cbd';ctx.lineWidth=1;ctx.strokeRect(x+10,y-41,width+14,24);
 ctx.fillStyle='#861591';ctx.fillText(label,x+17,y-29);ctx.restore();
}
export class TargetOverlay {
 constructor(container,{endpoint='/api/coverage/target-annotation',referenceEndpoint='/api/coverage/target-reference',changed=()=>{},focus=()=>{}}={}){
  this.endpoint=endpoint;this.referenceEndpoint=referenceEndpoint;this.changed=changed;this.focus=focus;this.container=container;this.key=null;this.annotation=null;this.error='';
  let enabled=true;try{enabled=localStorage.getItem('coverage.showDatasetTarget')!=='false';}catch{}
  container.style.cssText='padding:12px;margin:12px 0;border:1px solid #e3cbe8;border-radius:8px;background:#fffafd;font-size:12px;line-height:1.7';
  container.innerHTML='<label class="check"><input id="showDatasetTarget" type="checkbox">显示数据集目标标注</label><button id="locateDatasetTarget" class="secondary">定位任务目标</button><p id="datasetTargetStatus" role="status"></p><p id="datasetTargetCoordinates"></p><p id="datasetTargetDiagnostic"></p><details id="datasetTargetReferenceBox"><summary>任务目标参考图</summary><img id="datasetTargetReference" alt="数据集任务参考图片" style="display:block;width:100%;max-height:180px;object-fit:contain;background:white"></details><p style="color:#765477">洋红标记用于核对数据集位置，不代表已识别，也不参与自主搜索。当前仿真中是否存在该目标仍需核验。</p>';
  this.check=container.querySelector('#showDatasetTarget');this.check.checked=enabled;
  this.button=container.querySelector('#locateDatasetTarget');this.status=container.querySelector('#datasetTargetStatus');this.coordinates=container.querySelector('#datasetTargetCoordinates');this.diagnostic=container.querySelector('#datasetTargetDiagnostic');this.reference=container.querySelector('#datasetTargetReference');this.referenceBox=container.querySelector('#datasetTargetReferenceBox');
  this.check.onchange=()=>{try{localStorage.setItem('coverage.showDatasetTarget',String(this.check.checked));}catch{}if(this.check.checked){this.error='';this.loadingKey=null;}this.update(this.world,this.state);this.changed();};
  this.button.onclick=()=>{const target=this.active();if(target)this.focus(target);};this.render();
 }
 active(){return this.check.checked?matchingAnnotation(this.state,this.annotation):null;}
 update(world,state){
  this.world=world;this.state=state;const t=taskIdentity(state),key=t?`${state.id}:${t.region}:${t.id}`:null;
  if(key!==this.key){this.key=key;this.annotation=null;this.error='';this.loadingKey=null;this.diagnosticKey=null;}
  if(key&&this.check.checked&&!this.annotation&&!this.error&&this.loadingKey!==key){
   this.loadingKey=key;const query=new URLSearchParams({task:t.id,region:t.region});
   fetch(this.endpoint+'?'+query).then(async response=>{const data=await response.json();if(!response.ok)throw Error(data.error||'标注读取失败');if(!matchingAnnotation(state,data))throw Error('标注与当前任务不匹配');return data;}).then(data=>{if(this.key!==key)return;this.annotation=data;this.render();this.changed();}).catch(error=>{if(this.key!==key)return;this.error=error.message;this.render();this.changed();});
  }
  this.render();return this.active();
 }
 render(){
  const target=this.active();this.button.disabled=!target;this.coordinates.textContent='';this.diagnostic.textContent='';this.referenceBox.hidden=!target;
  if(!target)delete this.container.dataset.task;
  if(!this.check.checked){this.status.textContent='任务目标标注已隐藏';return;}
  if(!taskIdentity(this.state)){this.status.textContent='当前没有数据集目标任务';return;}
  if(!target){this.status.textContent=this.error?'目标标注不可用：'+this.error:'正在读取本任务的数据集标注…';return;}
  this.container.dataset.task=target.taskId;
  this.status.textContent=`${target.region} / 任务 ${target.taskId}：${target.description}`;
  const [e,n,h]=target.pointENU;this.coordinates.textContent=`数据集标注：E ${e.toFixed(2)} / N ${n.toFixed(2)} / 高程 ${h.toFixed(2)} m`;
  const signature=`${this.key}:${this.state.updatedAt??''}:${this.state.metrics?.elapsed}:${this.state.surfaceCoverage?.surfaceVoxels}`;
  if(signature!==this.diagnosticKey){this.diagnosticKey=signature;this.lastDiagnostic=targetDiagnostics(this.world,this.state,target);}
  const d=this.lastDiagnostic;
  if(d){const text=[d.insideROI?'标注点位于任务区域内':'标注点在任务区域外，请核对任务范围与数据集'];
   text.push(d.has3dEvidence?`标注点 1 m 内：${d.nearbyVoxels} 个实测表面体素${d.nearbyVoxels?'（附近表面已被观测，不等于目标已被识别）':''}`:'该记录没有可核对高度的三维观测数据');
   if(d.closestSearchHorizontalMetres!=null)text.push(`搜索阶段最近水平距离：${d.closestSearchHorizontalMetres.toFixed(1)} m`);
   text.push(d.confirmed?'任务有视觉确认记录，标注与检测位置仍分别显示':'任务尚未视觉确认目标');this.diagnostic.textContent=text.join('。')+'。';
  }
  const src=this.referenceEndpoint+'?'+new URLSearchParams({task:target.taskId,region:target.region});if(this.reference.getAttribute('src')!==src)this.reference.src=src;
 }
 paint(ctx,xy){paintTargetAnnotation(ctx,this.active(),xy);}
}

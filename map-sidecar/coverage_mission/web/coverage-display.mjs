// View fitting never changes recorded coverage or the search ROI.
export const searchReasons={no_feasible_view_or_return_reserve:'当前候选中没有同时满足航线、有效增益和剩余时间约束的新视点',budget_reserved_for_return:'剩余时间留给返航，停止新增搜索',time_budget:'达到时间预算',visual_multiframe_confirmation:'目标通过多帧与位置一致性确认',verified_domain_and_review_thresholds:'已验证目标范围满足覆盖与复查阈值',user_stop:'用户中止任务'};
Object.assign(searchReasons,{no_navigable_viewpoint:'候选位置均不满足障碍高度、净空或边界要求',no_connected_viewpoint:'没有找到连通当前位置和返航点的候选航线',viewpoints_exhausted:'当前候选视点已观测或没有新增观测价值，不代表全区排查完成',planning_time_slice_exhausted:'多次规划计算仍未得到可行视点'});
export function coverageColor(code,{blocked=true,scanned=true}={}){
 return ({0:[163,177,181,0],1:[248,235,215,70],2:scanned?[0,166,111,210]:[0,0,0,0],3:blocked?[247,193,77,145]:[248,235,215,70],4:[122,141,153,100],5:[139,115,180,95],6:[38,126,230,180]})[code]||[0,0,0,0];
}
// Derived only from confirmed faces at this instant, including in old replays.
// A blue lower hypothesis is not observed ground or a semantic tree label.
export function underlayerEvidence(world,seenFaces=[]){
 const f=world.surfaceModel?.faces||[],seen=new Set(seenFaces),tops=new Set(),columns=new Set(),lowerUnseenFaces=[];
 for(let i=0;i<f.length;i+=4)if(f[i+1]===0&&seen.has(i/4))tops.add(f[i]);
 for(let i=0;i<f.length;i+=4)if(f[i+1]===5&&!seen.has(i/4)&&tops.has(f[i])){lowerUnseenFaces.push(i/4);columns.add(f[i]);}
 return {lowerUnseenFaces,underlayerColumns:[...columns]};
}
export function heightSummaryStates(world,state){
 const s=state.surfaceCoverage;if(s?.version!==2)return state.states;
 const states=[...state.states],n=s.voxelWidth*s.voxelHeight,r=s.voxelResolution;
 for(const key of s.voxelKeys||[]){const id=((key%n)+n)%n,col=Math.floor((id%s.voxelWidth+.5)*r/world.resolution),row=Math.floor((Math.floor(id/s.voxelWidth)+.5)*r/world.resolution),cell=row*world.width+col;
  if(col>=0&&col<world.width&&row>=0&&row<world.height&&states[cell]!==2&&states[cell]!==6)states[cell]=5;
 }
 const blue=Array.isArray(s.underlayerColumns)?s.underlayerColumns:underlayerEvidence(world,s.seenFaces).underlayerColumns;
 for(const cell of blue)if(Number.isInteger(cell)&&cell>=0&&cell<states.length&&states[cell]!==2)states[cell]=6;
 return states;
}
export function scannedGrid(world,state){
 if(Array.isArray(state.fineCells))return {bounds:state.fineBounds,resolution:state.fineResolution,width:Math.round((state.fineBounds[2]-state.fineBounds[0])/state.fineResolution),ids:state.fineCells};
 return {bounds:world.bounds,resolution:world.resolution,width:world.width,ids:(state.states||[]).flatMap((code,i)=>code===2?[i]:[])};
}
export function activityBounds(world,state){
 let x=Infinity,y=Infinity,X=-Infinity,Y=-Infinity;
 const add=(a,b)=>{if(Number.isFinite(a)&&Number.isFinite(b)){x=Math.min(x,a);y=Math.min(y,b);X=Math.max(X,a);Y=Math.max(Y,b);}};
 const g=scannedGrid(world,state),r=g.resolution;
 for(const id of g.ids){const a=g.bounds[0]+id%g.width*r,b=g.bounds[1]+Math.floor(id/g.width)*r;add(a,b);add(a+r,b+r);}
 for(const p of state.trail||[])add(p[0],p[1]);if(state.pose)add(state.pose.x,state.pose.y);
 if(state.surfaceCoverage?.version===2){const s=state.surfaceCoverage,n=s.voxelWidth*s.voxelHeight,r=s.voxelResolution;for(const key of s.voxelKeys||[]){const id=((key%n)+n)%n;add(world.bounds[0]+(id%s.voxelWidth+.5)*r,world.bounds[1]+(Math.floor(id/s.voxelWidth)+.5)*r);}}
 if(!Number.isFinite(x))return [...world.bounds];
 const margin=Math.max(10,Math.max(X-x,Y-y)*.15),cx=(x+X)/2,cy=(y+Y)/2;
 const w=Math.max(60,X-x+2*margin),h=Math.max(60,Y-y+2*margin);
 return [cx-w/2,cy-h/2,cx+w/2,cy+h/2];
}
export function paintScannedBoundary(ctx,world,state,xy){
 const g=scannedGrid(world,state),ids=new Set(g.ids),r=g.resolution;
 ctx.save();ctx.beginPath();ctx.strokeStyle='#006d48';ctx.lineWidth=1.15;
 for(const id of ids){const col=id%g.width,row=Math.floor(id/g.width),[x,y]=xy([g.bounds[0]+col*r,g.bounds[1]+(row+1)*r]),[X,Y]=xy([g.bounds[0]+(col+1)*r,g.bounds[1]+row*r]);
  if(!ids.has(id+g.width)){ctx.moveTo(x,y);ctx.lineTo(X,y);}if(!ids.has(id-g.width)){ctx.moveTo(x,Y);ctx.lineTo(X,Y);}
  if(col===0||!ids.has(id-1)){ctx.moveTo(x,y);ctx.lineTo(x,Y);}if(col===g.width-1||!ids.has(id+1)){ctx.moveTo(X,y);ctx.lineTo(X,Y);}
 }ctx.stroke();ctx.restore();
}
export function coverageCaption(state){
 const m=state.metrics||{},s=state.search,pct=m.targetArea?100*m.coveredArea/m.targetArea:100*(m.coverage||0),area=v=>Math.round(v||0).toLocaleString();
 if(state.surfaceCoverage?.version===2)return `${s?.task?.region||''} · 三维参考表面：已观测 ${area(m.coveredArea)} m² / 待观测 ${area(m.remainingArea)} m² · 其中已知立面 ${area(m.facadeArea)} m² · 全区三维已知率：几何不完整，无法判定`;
 return `${state.predictionExecution?.scene||s?.task?.region||''} · ${state.predictionExecution?'实测候选地面 · ':state.surfaceCoverage?'旧版平面投影（不代表三维已知） · ':''}已扫 ${area(m.coveredArea)} m²（${pct.toFixed(3)}%） · 未扫 ${area(m.remainingArea)} m² · 未扫含未知 / 待校准 ${area(m.unknownArea)} m²`;
}
export function paintCurrentOcclusion(ctx,world,state,xy){
 if(!state.surfaceCoverage&&!state.predictionExecution)return;
 const fine=Array.isArray(state.fineBlocked),r=fine?state.fineResolution:world.resolution,b=fine?state.fineBounds:world.bounds,width=fine?Math.round((b[2]-b[0])/r):world.width;
 ctx.save();ctx.fillStyle='#f4bf3245';ctx.strokeStyle='#c38e14';ctx.lineWidth=.9;
 for(const id of (fine?state.fineBlocked:state.currentOccluded)||[]){if(!fine&&state.states?.[id]===6)continue;const col=id%width,row=Math.floor(id/width),[x,y]=xy([b[0]+col*r,b[1]+(row+1)*r]),[X,Y]=xy([b[0]+(col+1)*r,b[1]+row*r]);
  ctx.fillRect(x,y,X-x,Y-y);if(X-x>=2){ctx.beginPath();ctx.moveTo(x,Y);ctx.lineTo(X,y);ctx.stroke();}}
 ctx.restore();
}

import {heightSummaryStates,underlayerEvidence} from './coverage-display.mjs';
export function validateReplay(data){
 const w=data?.world,n=w?.width*w?.height;
 if(data?.schema!==1||!w||!Number.isInteger(n)||n<1||n>600000||!Array.isArray(w.bounds)||w.bounds.length!==4||!w.bounds.every(Number.isFinite)||!(w.resolution>0)||!Array.isArray(w.target)||w.target.length!==n||!Array.isArray(w.known)||w.known.length!==n||!Array.isArray(w.surface)||w.surface.length!==n||!Array.isArray(data.events)||data.events.length>30000)throw Error('无效的覆盖任务文件');
 if(!Number.isInteger(w.width)||!Number.isInteger(w.height)||w.width<1||w.height<1||w.bounds[2]<=w.bounds[0]||w.bounds[3]<=w.bounds[1]||!w.surface.every(Number.isFinite)||!w.target.every(v=>v===0||v===1)||!w.known.every(v=>v===0||v===1))throw Error('无效地图网格');
 let last=-1;
 for(const e of data.events){if(!Number.isFinite(e.t)||e.t<last||!e.pose||!['x','y','z','yaw','pitch'].every(k=>Number.isFinite(e.pose[k])))throw Error('无效回放时间或位姿');last=e.t;for(const key of ['new','visible','blocked','unknown'])if(!Array.isArray(e[key])||e[key].some(i=>!Number.isInteger(i)||i<0||i>=n))throw Error('无效覆盖索引');}
 if(!Array.isArray(data.trail)||data.trail.some(p=>!Array.isArray(p)||p.length<6||!p.every(Number.isFinite)))throw Error('无效航迹');
 if(data.predictionExecution&&data.events.some(e=>!Array.isArray(e.blue)||e.blue.some(i=>!Number.isInteger(i)||i<0||i>=n)))throw Error('无效上下层观测索引');
 if(data.search){const s=data.search;let previous=-1;
  if(!['searching','found','cleared_no_detection','inconclusive'].includes(s.outcome)||!Array.isArray(s.history)||!Array.isArray(s.detections)||s.history.length>30000||s.detections.length>30000||s.stoppedAt!=null&&(!Number.isFinite(s.stoppedAt)||s.stoppedAt<0))throw Error('无效目标搜索记录');
  for(const h of s.history){if(!Number.isFinite(h.t)||h.t<previous||![h.inspected,h.reviewed].every(v=>Number.isInteger(v)&&v>=0&&v<=n)||h.reviewed>h.inspected)throw Error('无效检测覆盖记录');previous=h.t;}
  for(const d of s.detections)if(!Number.isFinite(d.t)||d.t<0||!Array.isArray(d.pointENU)||d.pointENU.length!==3||!d.pointENU.every(Number.isFinite))throw Error('无效目标位置');
 }
 if(data.fineCells){const b=data.fineBounds,r=data.fineResolution;if(!Array.isArray(b)||b.length!==4||!b.every(Number.isFinite)||!(r>0)||b[2]<=b[0]||b[3]<=b[1])throw Error('无效细网格');
  const size=Math.round((b[2]-b[0])/r)*Math.round((b[3]-b[1])/r),check=a=>Array.isArray(a)&&a.every(i=>Number.isInteger(i)&&i>=0&&i<size);
  if(!check(data.fineCells)||!Number.isFinite(data.metrics?.targetArea)||data.metrics.targetArea<=0||data.events.some(e=>!['fineNew','fineVisible','fineBlocked'].every(k=>check(e[k]||[]))))throw Error('无效细网格覆盖索引');
 }
 if(data.surfaceCoverage?.version===2){
  const m=w.surfaceModel,s=data.surfaceCoverage;
  if(!m||m.version!==2||m.stride!==4||!Number.isInteger(m.count)||m.count<0||m.count>3000000||!Array.isArray(m.faces)||m.faces.length!==m.count*4||!m.faces.every(Number.isFinite)||![s.voxelWidth,s.voxelHeight].every(v=>Number.isInteger(v)&&v>0)||!(s.voxelResolution>0)||!(s.verticalResolution>0))throw Error('无效三维表面模型');
  for(let i=0;i<m.faces.length;i+=4)if(!Number.isInteger(m.faces[i])||m.faces[i]<0||m.faces[i]>=n||!Number.isInteger(m.faces[i+1])||m.faces[i+1]<0||m.faces[i+1]>5||m.faces[i+3]<0)throw Error('无效三维面片');
  const faces=a=>Array.isArray(a)&&a.every(i=>Number.isInteger(i)&&i>=0&&i<m.count);
  if(!['seenFaces','visibleFaces','occludedFaces'].every(k=>faces(s[k]))||!Array.isArray(s.voxelKeys)||!s.voxelKeys.every(Number.isSafeInteger)||data.events.some(e=>!['faceNew','faceVisible','faceOccluded'].every(k=>faces(e[k]))||!Array.isArray(e.voxelNew)||!e.voxelNew.every(Number.isSafeInteger)))throw Error('无效三维观测事件');
 }
 return data;
}
export function replayAt(data,t){
 const w=data.world,states=w.target.map((v,i)=>v?(w.known[i]?1:4):0),seen=new Set();let current=null;
 for(const e of data.events){if(e.t>t)break;for(const i of e.new)seen.add(i);current=e;}
 if(current){for(const i of current.blocked)states[i]=3;for(const i of current.unknown)states[i]=4;}
 if(data.predictionExecution&&current)for(const i of current.blue||[])states[i]=6;
 for(const i of seen)states[i]=2;
 let area=seen.size*w.resolution**2,target=w.target.reduce((a,b)=>a+!!b,0)*w.resolution**2;const fineSeen=new Set();
 if(data.fineCells){for(const e of data.events){if(e.t>t)break;for(const id of e.fineNew||[])fineSeen.add(id);}area=fineSeen.size*data.fineResolution**2;target=data.metrics.targetArea;}
 const trail=data.trail.filter(p=>p[3]<=t),decisions=(data.decisions||[]).filter(d=>d.t<=t);let length=0;
 for(let i=1;i<trail.length;i++)length+=Math.hypot(trail[i][0]-trail[i-1][0],trail[i][1]-trail[i-1][1],trail[i][2]-trail[i-1][2]);
 let search=data.search;
 if(search){const history=search.history.filter(h=>h.t<=t),last=history.at(-1),stopped=search.stoppedAt!=null&&search.stoppedAt<=t,n=search.groundTargetArea?search.groundTargetArea/w.resolution**2:w.target.reduce((a,b)=>a+!!b,0);search={...search,history,detections:search.detections.filter(d=>d.t<=t),outcome:stopped?search.outcome:'searching',reason:stopped?search.reason:'',stoppedAt:stopped?search.stoppedAt:null,inspectedCells:[],reviewedCells:[],inspectedCoverage:(last?.inspected||0)/Math.max(1,n),reviewedCoverage:(last?.reviewed||0)/Math.max(1,n),inspectedArea:(last?.inspected||0)*w.resolution**2,reviewedArea:(last?.reviewed||0)*w.resolution**2,processedFrames:history.filter(h=>h.valid).length,failedFrames:history.filter(h=>!h.valid).length,detectionSeconds:stopped?search.detectionSeconds:null};}
 if(data.surfaceCoverage?.version===2){
  const faces=new Set(),voxels=new Set(),model=w.surfaceModel,f=model.faces,totals=new Uint32Array(states.length),counts=new Uint32Array(states.length),occluded=new Set(current?.faceOccluded||[]);
  for(const e of data.events){if(e.t>t)break;for(const id of e.faceNew)faces.add(id);for(const key of e.voxelNew)voxels.add(key);}
  states.fill(4);area=0;target=0;let facade=0,roof=0,lower=0;const blockedColumns=new Set();
  for(let i=0;i<model.count;i++){const cell=f[i*4],kind=f[i*4+1],span=f[i*4+3],a=span?span*w.resolution:w.resolution**2;totals[cell]++;if(faces.has(i))counts[cell]++;if(occluded.has(i))blockedColumns.add(cell);if(occluded.has(i)&&!faces.has(i))states[cell]=3;
   if(kind!==5){target+=a;if(faces.has(i)){area+=a;if(kind)facade+=a;else roof+=a;}}else if(!faces.has(i))lower+=a;
  }
  for(let i=0;i<states.length;i++)states[i]=totals[i]?(counts[i]===totals[i]?2:counts[i]?5:states[i]===3?3:1):4;
  data={...data,groundEvents:[],groundMetrics:undefined,sensorFrames:[],currentOccluded:[...blockedColumns],surfaceCoverage:{...data.surfaceCoverage,seenFaces:[...faces],visibleFaces:current?.faceVisible||[],occludedFaces:current?.faceOccluded||[],voxelKeys:[...voxels],surfaceVoxels:voxels.size,...underlayerEvidence(w,faces)},metrics:{...data.metrics,surfaceVoxels:voxels.size,facadeArea:facade,roofGroundArea:roof,unverifiedLowerArea:lower,targetArea:target}};
  const summary=heightSummaryStates(w,{...data,states});for(let i=0;i<states.length;i++)states[i]=summary[i];
 }else if(data.surfaceCoverage)data={...data,currentOccluded:current?.blocked||[],sensorFrames:[],groundEvents:[],groundMetrics:undefined,surfaceCoverage:{...data.surfaceCoverage,voxelKeys:[],surfaceVoxels:current?.surfaceVoxels||0},metrics:{...data.metrics,surfaceVoxels:current?.surfaceVoxels||0}};
 return {...data,...(search?{search}:{}),...(data.predictionExecution?{predictionExecution:{...data.predictionExecution,phase:'replay',completedFrames:current?.executedFrames||0},currentOccluded:current?.blocked||[]}:{}),...(data.fineCells?{fineCells:[...fineSeen],fineVisible:current?.fineVisible||[],fineBlocked:current?.fineBlocked||[]}:{}),status:'replay',reason:'按所选时间展示历史观测；未使用之后的扫描结果。',states,visible:current?.visible||[],pose:data.cameraOnly?null:trail.length?{x:trail.at(-1)[0],y:trail.at(-1)[1],z:trail.at(-1)[2],yaw:trail.at(-1)[4],pitch:trail.at(-1)[5]}:current?.pose||data.events[0]?.pose||data.pose,plan:[],candidates:[],decisions,trail,history:data.history.filter(p=>p.t<=t),metrics:{...data.metrics,elapsed:t,coveredArea:area,remainingArea:target-area,coverage:area/Math.max(1,target),observedFrames:data.events.filter(e=>e.t<=t).length,searchStoppedAt:search?.stoppedAt??null,detectionSeconds:search?.detectionSeconds??null,largestUnseenArea:null,pathLength:Math.round(length*100)/100,planningMs:decisions.at(-1)?.plannerMs||0,planningTotalSeconds:Math.round(decisions.reduce((s,d)=>s+(d.plannerMs||0),0))/1000},replay:true};
}

import {validateReplay,replayAt} from './replay.mjs';
import {DistrictView} from './district-view.mjs';
import {SurfaceView,columnDescription} from './surface-view.mjs';
import {TargetOverlay} from './target-overlay.mjs';
import {activityBounds,coverageColor,paintScannedBoundary,paintCurrentOcclusion,coverageCaption,searchReasons,heightSummaryStates} from './coverage-display.mjs';
const $=id=>document.getElementById(id),canvas=$('map'),ctx=canvas.getContext('2d');
let state=null,world=null,layer='coverage',view=null,replay=null,replayMode=false,background=null,polling=false,drag=null,moved=false;
let bitmap=document.createElement('canvas'),bitmapKey='',selected=null;
let activityFollow=false;
const surfaceView=new SurfaceView($('surfaceMap'),$('surfaceTargetLabel'));let surfaceTask=null;
const targetOverlay=new TargetOverlay($('targetAnnotationControls'),{changed:()=>{renderSurface();draw();},focus:focusDatasetTarget});
let searchClock=null;
const districtView=new DistrictView(()=>requestAnimationFrame(draw));let lastCameraRefresh=0,lastEvidenceRefresh=0;
const statuses={ready:'准备就绪',running:'扫描中',paused:'已暂停',pausing:'正在暂停',stopping:'正在停止',stopped:'已停止',complete:'任务完成',error:'任务异常',preview:'真实底图预览',replay:'历史回放'};
const strategies={dynamic:'动态视角',lawnmower:'固定扫线',rotate:'原地转向','saved-route':'执行保存的预测航线'};
const modes={synthetic:'合成场景验证','atlas-preview':'真实底图 · 未开始观测','live-observe':'真实深度 · 只读观测','live-control':'真实深度 · 连续飞行'};
const searchOutcomes={searching:'正在寻找目标',found:'发现目标 · 多帧确认',cleared_no_detection:'达到排查标准 · 未发现目标',inconclusive:'搜索结束 · 结论未定'};
function toast(message){$('toast').textContent=message;$('toast').hidden=false;clearTimeout(toast.timer);toast.timer=setTimeout(()=>$('toast').hidden=true,6500);}
async function api(path,data){const res=await fetch('/api/coverage/'+path,data===undefined?{}:{method:'POST',headers:{'Content-Type':'application/json'},body:JSON.stringify(data)});const body=await res.json();if(!res.ok)throw Error(body.error||'请求失败');return body;}
function download(data,name,type){const a=document.createElement('a'),url=URL.createObjectURL(new Blob([data],{type}));a.href=url;a.download=name;a.click();setTimeout(()=>URL.revokeObjectURL(url),1000);}
function setWorld(w){const newTask=state?.id!==setWorld.taskId;setWorld.taskId=state?.id;world=w;view=[...w.bounds];bitmapKey='';selected=null;background=null;$('mapTitle').textContent=state?.predictionExecution?`${state.predictionExecution.scene} · 紫色预测航线执行`:w.name;$('mapBadge').textContent=`覆盖采样 ${w.resolution} m · 高 DPI 矢量航迹`;
 if(newTask&&state?.external&&!replayMode)$('mapRegion').value=state.predictionExecution?'task':'activity';
 if(state?.predictionExecution&&!$('strategy').querySelector('[value="saved-route"]'))$('strategy').add(new Option('执行保存的预测航线','saved-route'));
 if(!state?.predictionExecution)$('strategy').querySelector('[value="saved-route"]')?.remove();
 if(!replayMode){$('source').value=w.metadata?.source==='synthetic'?w.metadata.scenario:w.metadata?.region||w.name;$('resolution').value=String(w.metadata?.region==='District01'?.5:w.resolution);$('resolution').disabled=w.metadata?.region==='District01';$('ground').disabled=w.metadata?.calibrated||false;$('strategy').value=state.strategy;$('budget').value=state.config.budget;$('maxAltitude').value=state.config.max_altitude;$('ground').value=w.metadata?.groundAssumption||0;}
 if(!replayMode){$('objective').value=state.search?'target_search':'coverage';if(state.search?.task?.id!=='synthetic'&&state.search?.task?.id)$('taskId').value=state.search.task.id;}
 if(w.metadata?.source==='atlas'){districtView.load().then(()=>setMapView()).catch(e=>toast(e.message));$('precision').textContent=state.predictionExecution?`原始影像 0.1 m · 实测原生地面 ${w.resolution} m · 预测路线不计入观测覆盖`:`原始影像 0.1 m · 三维面片水平采样 ${w.resolution} m · 不同高度、不同立面分别记录`;} 
 else if(w.metadata?.source==='atlas'&&!replayMode){const im=new Image();im.onload=()=>{background=im;draw();};im.onerror=()=>toast('高清 RGB 底图不可用，继续显示真实高程网格');im.src='/api/coverage/atlas-image?t='+Date.now();}
}
function render(){if(!state||!world)return;const m=state.metrics;
 state.states=heightSummaryStates(world,state);
 targetOverlay.update(world,state);
 renderSearch();renderSearchClock();
 $('mode').textContent=replayMode?(state.mode==='synthetic'?'合成任务回放':'实测任务回放'):modes[state.mode]||state.mode;$('status').textContent=statuses[state.status]||state.status;
 if(state.external&&!replayMode){$('mode').textContent='命令行任务监控';if(state.externalPhase==='landing')$('status').textContent='正在降落';else if(state.externalStale)$('status').textContent='任务连接中断';}
 if(state.status==='complete'&&state.search?.outcome==='inconclusive')$('status').textContent='飞行结束 · 未确认目标';
 if(!replayMode&&state.externalPhase==='landing')$('status').textContent='正在降落';
 if(!replayMode&&state.externalPhase==='landing_failed')$('status').textContent=state.externalStale?'降落未完成 · 连接中断':'降落失败 · 保留悬停';
 $('feedStatus').textContent=state.external?`正在显示命令行任务 ${state.id}。${state.workerActive?'在终端 Ctrl+C 停止；网页仅监控。':'结果已保存，可回放航迹和覆盖。'}`:'正在显示网页创建的任务。';
 if(state.predictionExecution){const e=state.predictionExecution;$('mode').textContent='8771 预测航线执行同步';$('status').textContent=({preflight:'路线校验中',starting:'正在起飞',running:'按保存路线飞行',paused:'悬停暂停',returning:'返航中',landing:'正在降落',complete:'执行结束',error:'执行异常',landing_failed:'降落待确认'}[e.phase]||statuses[state.status]||state.status);$('feedStatus').textContent=`来源 ${e.sourceId||'已保存预测'} · ${e.sourceHash?`路线 ${e.sourceHash.slice(0,12)} · `:''}已完成 ${e.completedFrames||0}/${e.totalFrames||0} 个航线采样点。紫色虚线为保存路线，橙色虚线为经过校验的接入/执行段，蓝色实线为真实轨迹。控制入口：127.0.0.1:8771；本页只监控。`;}
 if(!replayMode&&state.externalPhase==='landing_failed')$('feedStatus').textContent=state.predictionExecution?'降落未完成，控制权尚未释放。请在 8771 页面点击停止重试降落；本页只同步显示。':'降落未完成，控制权尚未释放。在原终端按 Ctrl+C 重试经校验的降落；请勿启动另一飞行任务。';
 const three=state.surfaceCoverage?.version===2;
 $('legendKnown').textContent=three?'俯视绿色：该格已建模各层均已观测':state.surfaceCoverage?'旧版绿色：水平投影，不代表三维已知':'绿色：累计已观测地面';$('legendPartial').style.display=three?'':'none';$('legendUnderlayer').style.display=three||state.predictionExecution?'':'none';
 $('coverage').replaceChildren(document.createTextNode(three?Number(m.surfaceVoxels||0).toLocaleString():(100*m.coveredArea/Math.max(1e-9,m.targetArea)).toFixed(m.coverage<.01?3:1)),Object.assign(document.createElement('span'),{textContent:three?' 格':'%'}));
 $('coverageCaption').textContent=coverageCaption(state);
 $('coverageLabel').textContent=three?'已知三维表面 · 0.5 m 体素':state.surfaceCoverage?'旧版平面投影比例':'累计地面覆盖';
 $('areaMeaning').textContent=three?`三维参考表面观测率 ${(100*m.coverage).toFixed(1)}%；含立面，不代表全区已知率`:state.surfaceCoverage?'历史二维统计，不代表三维已知区域':'去重后的地面采样面积估计';
 $('meter').style.width=(m.coverage*100)+'%';$('areas').textContent=`${Math.round(m.coveredArea).toLocaleString()} / ${Math.round(m.remainingArea).toLocaleString()}`;
 $('elapsed').textContent=`${m.elapsed.toFixed(1)} / ${m.budget}`;$('planning').textContent=`累计规划 ${Number(m.planningTotalSeconds||0).toFixed(2)} s · 最近 ${Math.round(m.planningMs)} ms`;
 $('largest').textContent=state.surfaceCoverage?.version===2?'未完整建模':m.largestUnseenArea==null?(state.predictionExecution?'未统计':world.metadata?.region==='District01'?'全区统计':'回放中'):Math.round(m.largestUnseenArea).toLocaleString();$('unknown').textContent=state.surfaceCoverage?.version===2?`下层待验证 ${Math.round(m.unverifiedLowerArea||0)} m²`:`未知几何 ${Math.round(m.unknownArea)} m²`;
 $('pathLength').textContent=`航程 ${m.pathLength} m`;$('land').disabled=replayMode||!!state.workerActive||state.mode!=='live-control';$('fly').disabled=replayMode||!!state.workerActive;$('observe').disabled=replayMode||!!state.workerActive;
 const explanation=state.reason?({returned_home:'扫描结束，已返回起点。',no_feasible_gain:'当前候选范围内没有预算可行的新增覆盖视点。',time_budget:'已达到任务时间预算。',user_stop:'任务已停止，记录已保留。','saved-route-complete':'保存的预测路线已执行完，返回实际起点。','saved-route-blocked':'实测障碍阻断保存路线，已停止继续执行并返航。','return-reserve':'剩余时间留给返航，停止继续执行路线。'}[state.reason]||state.reason):'';
 $('notice').textContent=[world.metadata?.warning,explanation||(state.mode==='synthetic'?'合成场景 + 独立几何传感器；尚未代表真实城市实测。':'仅真实深度确认后累计扫描覆盖。')].filter(Boolean).join(' ');
 $('start').disabled=!!state.workerActive||replayMode||['preview','complete','stopped','error'].includes(state.status);$('step').disabled=$('start').disabled;
 $('configure').disabled=!!state.workerActive;$('compare').disabled=!!state.workerActive||state.benchmark?.status==='running';$('export').disabled=!!state.workerActive||replayMode;
 $('strategy').disabled=!!state.predictionExecution||!!state.workerActive;
 if(state.predictionExecution)$('configure').disabled=true;
 $('searchCompare').disabled=$('compare').disabled;
 if(state.external){for(const id of ['start','step','pause','stop','fly','observe','land'])$(id).disabled=true;}
 const d=state.decisions?.at(-1),candidate=state.candidates?.[0];
 $('decision').textContent=candidate?`建议视点 E ${candidate.x.toFixed(1)} / N ${candidate.y.toFixed(1)}，高程 ${candidate.z.toFixed(1)} m。预计新增 ${candidate.gain} m²，动作 ${candidate.seconds} s。`:
 d?`最近决策：飞向 E ${d.target.x.toFixed(1)} / N ${d.target.y.toFixed(1)}，预计新增 ${d.gain} m²。`:state.mode==='atlas-preview'?'真实底图已加载。可接入只读深度观测，也可在满足起飞与控制权条件后执行规划航线。':'尚无新的视点决策。';
 if(state.predictionExecution){const e=state.predictionExecution;$('decision').textContent=`保存航线执行：${e.completedFrames||0}/${e.totalFrames||0} 个采样点。${e.stopReason||state.reason||'依次执行校验后的航段；相机实际确认才会增加绿色。'}`;$('areaMeaning').textContent='实际深度确认的原生候选地面；不代表全部三维表面，紫线覆盖预测不计入实测。';}
 const routeLegend=document.querySelector('.legend .route')?.parentElement;if(routeLegend){routeLegend.lastChild.textContent=state.predictionExecution?'蓝色实线：真实轨迹；紫色虚线：保存路线':'深紫线：飞行路线';routeLegend.querySelector('i').style.background=state.predictionExecution?'#087cae':'';}
 $('showPlan').parentElement.lastChild.textContent=state.predictionExecution?'保存的紫色路线与执行段':'下一段计划航线';
 if(!replayMode){$('timeline').disabled=!replay;$('timeLabel').textContent='实时观测';}
 if(activityFollow)view=activityBounds(world,state);
 renderSurface();draw();drawChart();if(state.benchmark){if(state.benchmark.objective==='target_search')renderSearchBench(state.benchmark);else renderBench(state.benchmark);}
 if(replayMode)$('liveCamera').style.display='none';
 else if(world.metadata?.source==='atlas'&&Date.now()-lastCameraRefresh>4000){lastCameraRefresh=Date.now();$('liveCamera').style.display='block';$('liveCamera').src='/api/coverage/live-camera?t='+lastCameraRefresh;}
 if(Date.now()-lastEvidenceRefresh>10000){lastEvidenceRefresh=Date.now();refreshEvidence();}
}
function renderSurface(){
 if(!state||!world)return;
 const available=state.surfaceCoverage?.version===2&&!!world.surfaceModel;
 $('surfacePanel').hidden=!available;
 if(available)$('surfaceHint').textContent=(state.cameraOnly?'独立相机探针验证：无人机未飞行，这些点不计入搜索成绩。':'')+'拖动旋转 · 滚轮缩放 · 限定最高高程可揭开上层查看下方。绿色为实测表面，黄色为最近视角遮挡（可叠在历史绿色上），蓝色为上层已观测、下层待确认；米色未观测，灰色下层几何待验证。'+(state.cameraOnly?'':'橙红点为无人机，深紫线为三维航迹。');
 if(!available){$('surfaceMeaning').textContent=state.predictionExecution?'当前同步的是实际深度确认的原生候选地面，不代表全部三维表面已观测。':state.surfaceCoverage?'这是旧版二维投影记录，不能表示三维已知区域。旧数据缺少逐面观测证据，需要使用新版重新运行任务。':'合成地面覆盖测试；接入真实任务后显示按高度和立面分开的三维观测。';return;}
 $('surfaceMeaning').textContent='三维上层绿色与下层蓝色独立记录；蓝色下层只是待验证的几何假设，不计入已知面积。俯视蓝色表示上层已观测、下层待确认；紫色表示其他部分高度 / 立面已知。俯视绿色仅表示该格模型各层已观测，不能证明未建模几何已知。';
 if(!surfaceView.gl){$('surfaceHint').textContent='浏览器未启用 WebGL，三维视图不可用；俯视紫色仍表示部分高度已知。请启用图形加速后刷新。';return;}
 surfaceView.target=targetOverlay.active();surfaceView.options={scanned:$('showScanned').checked,blocked:$('showBlocked').checked,trail:$('showTrail').checked};surfaceView.update(world,state);
 if(surfaceTask!==state.id||!surfaceView.customLimits){surfaceTask=state.id;surfaceView.limits=[...surfaceView.range];$('surfaceLow').value=surfaceView.range[0];$('surfaceHigh').value=surfaceView.range[1];surfaceView.draw();}
 surfaceView.draw();
}
for(const id of ['surfaceLow','surfaceHigh'])$(id).onchange=()=>{const low=Number($('surfaceLow').value),high=Number($('surfaceHigh').value);if(Number.isFinite(low)&&Number.isFinite(high)&&low<high){surfaceView.customLimits=true;surfaceView.limits=[low,high];surfaceView.draw();}};
$('surfaceReset').onclick=()=>{if(!surfaceView.range)return;surfaceView.yaw=-.55;surfaceView.elevation=.65;surfaceView.zoom=1;surfaceView.centerOverride=null;surfaceView.customLimits=false;surfaceTask=null;renderSurface();};
window.addEventListener('resize',()=>surfaceView.draw());
function focusDatasetTarget(target){
 if(!world)return;const [x,y]=target.pointENU;activityFollow=false;view=[x-40,y-40,x+40,y+40];$('mapRegion').value='task';
 layer='coverage';document.querySelectorAll('[data-layer]').forEach(b=>b.classList.toggle('selected',b.dataset.layer===layer));
 surfaceView.focusTarget(target);draw();$('mapTitle').scrollIntoView({block:'start',behavior:'smooth'});
}
function renderSearchClock(){
 const s=state?.search;$('searchTimer').hidden=!s;if(!s){searchClock=null;return;}
 // Search ends before return flight; keep its recorded stop time during return and replay.
 const stopped=s.stoppedAt!=null,elapsed=Math.max(0,stopped?s.stoppedAt:state.metrics.elapsed);
 const running=!replayMode&&!stopped&&s.outcome==='searching'&&state.status==='running'&&state.workerActive&&!state.externalStale&&state.mode!=='synthetic'&&(!state.external||state.externalPhase==='search');
 const key=JSON.stringify([state.id,state.updatedAt,elapsed,state.status,s.outcome,state.externalPhase,!!running,replayMode]);
 const now=performance.now();
 if(searchClock?.key!==key)searchClock={key,at:now};
 // Repeated polling of the same snapshot must not restart the local clock.
 const sinceUpdate=(now-searchClock.at)/1000,waiting=state.externalStale||running&&sinceUpdate>=45;
 const seconds=elapsed+(running&&!waiting?sinceUpdate:0),tenths=Math.round(seconds*10);
 $('searchTime').textContent=`${String(Math.floor(tenths/600)).padStart(2,'0')}:${String(Math.floor(tenths/10)%60).padStart(2,'0')}.${tenths%10}`;
 const phase=replayMode?(stopped?'回放 · 搜索已结束':'回放'):stopped?'搜索已结束':waiting?'等待任务更新':running||state.status==='running'?'搜索中':['paused','pausing'].includes(state.status)?'已暂停':['ready','preview'].includes(state.status)?'等待开始':'搜索已停止';
 $('searchTimeDetail').textContent=`${seconds.toFixed(1)} 秒 · ${phase}`;
}
function renderSearch(){const s=state.search;$('searchPanel').hidden=!s;if(!s)return;
 $('searchOutcome').textContent=state.status==='preview'?'目标任务已载入 · 等待启动':searchOutcomes[s.outcome]||s.outcome;
 $('searchTarget').textContent=`任务 ${s.task.id}：${s.task.description}`;
 $('searchProgress').textContent=`有效检测覆盖 ${(s.inspectedCoverage*100).toFixed(1)}% · 换视点复查 ${(s.reviewedCoverage*100).toFixed(1)}% · 有效检测 ${s.processedFrames} 帧 / 失败 ${s.failedFrames} 帧 · 识别耗时 ${s.detectionSeconds??0} s${s.stoppedAt==null?'':` · 停止搜索 ${s.stoppedAt.toFixed(1)} s`}`;
 $('searchConclusion').textContent=s.outcome==='found'?'视觉多帧确认目标，已记录检测位置；该结论尚非独立真值验收。':s.outcome==='cleared_no_detection'?'在已验证的目标范围和检测条件下达到排查标准，未发现目标；这是一项有条件的排查结论。':s.outcome==='inconclusive'?'未确认目标，排查未完成，不能判定区域内没有目标。':s.clearanceBlockedBy.length?'当前地面覆盖不支持排除全部目标：目标可能在立面，或目标范围／漏检率尚未验证。':'达到覆盖与复查阈值才可结束排查；否则到时保留“结论未定”。';
 $('searchReason').textContent=s.reason?`停止原因：${searchReasons[s.reason]||s.reason}（${s.reason}）。搜索 ${s.stoppedAt?.toFixed(2)??'—'} s / 预算 ${state.metrics.budget} s；含返航 ${state.metrics.elapsed.toFixed(2)} s。`:'';
 const landing=state.landing;$('landingResult').textContent=replayMode?'':landing?`降落：${landing.groundContact&&landing.disarmed&&landing.apiControl===false?'已接地、停桨并释放控制权':'尚未确认完成'}。`:state.externalPhase==='landing'?'正在降落，最终结果随后更新。':'';
 if(state.finalResult?.error&&!replayMode)$('landingResult').textContent+=' 执行错误：'+state.finalResult.error;
 if(!replayMode&&state.finalResult?.landingError)$('landingResult').textContent=`降落失败，保留悬停：${state.finalResult.landingError}。搜索结果已保存；尚未确认接地、停桨和释放控制权。`;
 if(!replayMode&&state.externalPhase==='landing'&&state.finalResult?.landingError)$('landingResult').textContent=`正在重试降落；上次未通过原因：${state.finalResult.landingError}。尚未确认接地和释放控制权。`;
}
function renderSearchBench(report){$('searchBenchStatus').textContent=report.status==='running'?`运行中 ${report.rows?.length||0} / 18`:report.status==='error'?report.error:report.rows?.length?'模拟回归完成 · 真实最佳时间待实测':'尚未运行';const body=$('searchBenchRows');body.replaceChildren();for(const [index,r] of (report.rows||[]).entries()){const tr=document.createElement('tr');for(const v of [`${r.scenario} / ${r.targetPresent?'有目标':'无目标'}`,strategies[r.strategy],r.budget+' s',searchOutcomes[r.outcome]||r.outcome,r.searchStoppedAt?.toFixed(1)+' s',(r.coverage*100).toFixed(1)+'%',(r.inspectedCoverage*100).toFixed(1)+'%']){const td=document.createElement('td');td.textContent=v;tr.append(td);}const td=document.createElement('td'),button=document.createElement('button');button.textContent='回放';button.disabled=report.status==='running';button.onclick=async()=>{try{openReplay(await api('search-replay?row='+index),true);}catch(e){toast(e.message);}};td.append(button);tr.append(td);body.append(tr);}}
async function refreshEvidence(){if(state?.external){$('liveEvidence').textContent=state.predictionExecution?`预测航线执行 ${state.predictionExecution.sourceId||''} · 实测地面 ${state.metrics.coveredArea} m² · ${state.metrics.elapsed.toFixed(1)} / ${state.metrics.budget} s。相机与轨迹由 8771 执行会话同步，不包含目标检测。`:`当前命令行任务 ${state.id} · ${searchOutcomes[state.search?.outcome]||state.reason} · 扫描 ${state.metrics.coveredArea} m² · ${state.metrics.elapsed.toFixed(1)} / ${state.metrics.budget} s。下方显示本任务最近保存的相机／候选证据图。`;$('liveReplay').disabled=!!state.workerActive;return;}try{const e=await api('live-evidence');if(e.status==='pending')return;const s=e.summary||{};$('liveEvidence').textContent=`历史地面覆盖${e.status==='passed'?'验收通过':'验收未通过'}（非目标搜索验收） · 实际航程 ${s.actualDistance} m · ${s.realFrames} 帧深度 · 已扫 ${s.coveredArea} m² · ${s.elapsed} / ${s.budget} s · 返航误差 ${s.returnError} m。`;$('liveReplay').disabled=false;}catch{}}
function transform(){const W=canvas.clientWidth,H=canvas.clientHeight,pad=30,s=Math.min((W-pad*2)/(view[2]-view[0]),(H-pad*2)/(view[3]-view[1]));const ox=(W-(view[2]-view[0])*s)/2,oy=(H-(view[3]-view[1])*s)/2;return {s,xy:p=>[ox+(p[0]-view[0])*s,oy+(view[3]-p[1])*s],world:p=>[view[0]+(p[0]-ox)/s,view[3]-(p[1]-oy)/s]};}
function resize(c){const dpr=Math.min(window.devicePixelRatio||1,3),w=Math.round(c.clientWidth*dpr),h=Math.round(c.clientHeight*dpr);if(c.width!==w||c.height!==h){c.width=w;c.height=h;}const cctx=c.getContext('2d');cctx.setTransform(dpr,0,0,dpr,0,0);return cctx;}
function raster(){const key=[state.id,state.metrics.observedFrames,state.metrics.elapsed,layer,$('showBlocked').checked,$('showScanned').checked].join(':');if(key===bitmapKey)return;bitmapKey=key;
 bitmap.width=world.width;bitmap.height=world.height;const bc=bitmap.getContext('2d'),im=bc.createImageData(world.width,world.height),z=world.surface.filter(v=>v>-9999);const max=Math.max(1,...z.filter((_,i)=>i%Math.max(1,Math.floor(z.length/10000))===0));
 for(let i=0;i<state.states.length;i++){const code=state.states[i];let color=[240,244,238,255];
  if(layer==='coverage'){color=({0:[163,177,181,255],1:[239,243,235,255],2:[116,201,159,215],3:$('showBlocked').checked?[247,214,127,245]:[239,243,235,255],4:[190,200,206,255],5:[139,115,180,95],6:[38,126,230,180]})[code];}
  else if(layer==='height'){const v=world.surface[i];const t=Math.max(0,Math.min(1,v/max));color=v<-9999?[190,200,206,255]:[Math.round(220-145*t),Math.round(239-95*t),Math.round(227-55*t),255];}
  else if(layer==='semantic')color=!world.known[i]?[190,200,206,255]:world.target[i]?[231,242,228,255]:[164,184,199,255];
  else if(layer==='difficulty'){const v=world.surface[i],x=i%world.width,y=Math.floor(i/world.width);let edge=0;for(const [dx,dy] of [[1,0],[-1,0],[0,1],[0,-1]]){const j=(y+dy)*world.width+x+dx;if(x+dx>=0&&x+dx<world.width&&y+dy>=0&&y+dy<world.height&&world.surface[j]>-9999)edge=Math.max(edge,Math.abs(v-world.surface[j]));}const t=Math.min(1,edge/20+(code===3?.45:0));color=!world.known[i]?[190,200,206,255]:[Math.round(235+15*t),Math.round(242-95*t),Math.round(222-110*t),255];}
  else color=world.target[i]?[239,243,235,255]:[162,177,183,255];
  if(layer==='coverage'&&world.metadata?.source==='atlas')color=coverageColor(code,{blocked:$('showBlocked').checked,scanned:$('showScanned').checked});
  else if(layer==='coverage'&&code===2&&!$('showScanned').checked)color=[239,243,235,255];
  const row=world.height-1-Math.floor(i/world.width),j=(row*world.width+i%world.width)*4;im.data.set(color,j);
 }bc.putImageData(im,0,0);
}
function line(points,color,width=2,dash=[]){if(points.length<2)return;const {xy}=transform();ctx.beginPath();points.forEach((p,i)=>{const [x,y]=xy(p);i?ctx.lineTo(x,y):ctx.moveTo(x,y);});ctx.strokeStyle=color;ctx.lineWidth=width;ctx.setLineDash(dash);ctx.stroke();ctx.setLineDash([]);}
function draw(){if(!state||!world||!view)return;resize(canvas);const W=canvas.clientWidth,H=canvas.clientHeight,{s,xy}=transform();ctx.clearRect(0,0,W,H);ctx.fillStyle='#f5f8f6';ctx.fillRect(0,0,W,H);
 const [l,t]=xy([world.bounds[0],world.bounds[3]]),[r,b]=xy([world.bounds[2],world.bounds[1]]);const district=world.metadata?.region==='District01';raster();ctx.imageSmoothingEnabled=false;
 if(background&&['base','coverage'].includes(layer)){ctx.drawImage(background,l,t,r-l,b-t);ctx.globalAlpha=layer==='coverage'?.7:.12;}
 if(district){ctx.globalAlpha=1;districtView.paint(ctx,view,xy,layer==='coverage'&&state.surfaceCoverage?'surface':layer);if(layer==='coverage'){if(state.surfaceCoverage?.version===2)ctx.drawImage(bitmap,l,t,r-l,b-t);else{if($('showScanned').checked)districtView.paintFine(ctx,state,xy);districtView.paintCurrent(ctx,state,xy,$('showBlocked').checked&&!state.surfaceCoverage,$('showVisible').checked);}}$('mapBadge').textContent=`已绘制影像 ${districtView.finest??'加载中'} m · 实测体素 0.5 m · 参考几何 ${world.resolution} m`;}
 else if(world.metadata?.source==='atlas'){districtView.paint(ctx,view,xy,layer==='coverage'&&state.surfaceCoverage?'surface':layer);if(layer==='coverage'||layer==='semantic'){ctx.imageSmoothingEnabled=false;ctx.drawImage(bitmap,l,t,r-l,b-t);}$('mapBadge').textContent=`已绘制影像 ${districtView.finest??'加载中'} m · 当前任务覆盖采样 ${world.resolution} m`;}
 else ctx.drawImage(bitmap,l,t,r-l,b-t);ctx.globalAlpha=1;ctx.save();ctx.beginPath();ctx.rect(l,t,r-l,b-t);ctx.clip();
 // Light metre grid, screen-space hatch, and real computed visibility boundary.
 ctx.strokeStyle='#668e7a15';ctx.lineWidth=.6;const spacing=(view[2]-view[0])>200?50:10;
 for(let x=Math.ceil(world.bounds[0]/spacing)*spacing;x<world.bounds[2];x+=spacing)line([[x,world.bounds[1]],[x,world.bounds[3]]],'#537b7112',.6);
 for(let y=Math.ceil(world.bounds[1]/spacing)*spacing;y<world.bounds[3];y+=spacing)line([[world.bounds[0],y],[world.bounds[2],y]],'#537b7112',.6);
 const visible=new Set(state.visible||[]),cw=world.resolution*s;
 if(layer==='coverage'&&!district)for(let i=0;i<state.states.length;i++){
   const col=i%world.width,row=Math.floor(i/world.width),[x,y]=xy([world.bounds[0]+col*world.resolution,world.bounds[1]+(row+1)*world.resolution]);
   if(state.states[i]===3&&$('showBlocked').checked){ctx.strokeStyle='#b17e2b66';ctx.lineWidth=.8;ctx.beginPath();ctx.moveTo(x,y+cw);ctx.lineTo(x+cw,y);ctx.stroke();}
   if(state.states[i]===4&&cw>=3){ctx.fillStyle='#7f919866';ctx.fillRect(x+cw*.4,y+cw*.4,1,1);}
   if($('showVisible').checked&&visible.has(i)){
     ctx.strokeStyle='#009f7acc';ctx.lineWidth=1.3;ctx.beginPath();
     if(row===world.height-1||!visible.has(i+world.width)){ctx.moveTo(x,y);ctx.lineTo(x+cw,y);}
     if(row===0||!visible.has(i-world.width)){ctx.moveTo(x,y+cw);ctx.lineTo(x+cw,y+cw);}
     if(col===0||!visible.has(i-1)){ctx.moveTo(x,y);ctx.lineTo(x,y+cw);}
     if(col===world.width-1||!visible.has(i+1)){ctx.moveTo(x+cw,y);ctx.lineTo(x+cw,y+cw);}ctx.stroke();
   }
 }
 if(layer==='coverage'&&$('showBlocked').checked)paintCurrentOcclusion(ctx,world,state,xy);
 for(const building of world.buildings||[]){const [x,y,X,Y]=building.bounds,[a,c]=xy([x,Y]),[d,e]=xy([X,y]);ctx.fillStyle='#40556012';ctx.fillRect(a+3,c+4,d-a,e-c);ctx.fillStyle=layer==='height'?'#739b9c':'#9eafb6';ctx.fillRect(a,c,d-a,e-c);ctx.strokeStyle='#748d99';ctx.lineWidth=1.2;ctx.strokeRect(a,c,d-a,e-c);if(d-a>24){ctx.fillStyle='#f8fbfc';ctx.font='10px Segoe UI';ctx.textAlign='center';ctx.fillText(building.height+' m',(a+d)/2,(c+e)/2+4);}}
 if($('showPlan').checked&&state.predictionExecution){const reference=state.referencePlan||state.plan||[];line(reference,'#8b43ad',2.6,[7,4]);const adjusted=reference.length!==(state.plan||[]).length||reference.some((p,i)=>p.some((v,k)=>Math.abs(v-(state.plan?.[i]?.[k]??Infinity))>.01));if(adjusted)line(state.plan||[],'#dc8c25',1.8,[3,7]);}
 if($('showTrail').checked){const actualColor=state.predictionExecution?'#087cae':'#4a2473';line(state.trail,'#ffffffa0',4);line(state.trail,actualColor,2.3);for(let i=10;i<state.trail.length;i+=16){const a=xy(state.trail[i-2]),b=xy(state.trail[i]);if(Math.hypot(b[0]-a[0],b[1]-a[1])<2)continue;const angle=Math.atan2(b[1]-a[1],b[0]-a[0]);ctx.save();ctx.translate(...b);ctx.rotate(angle);ctx.fillStyle=actualColor;ctx.beginPath();ctx.moveTo(4,0);ctx.lineTo(-4,-3);ctx.lineTo(-4,3);ctx.fill();ctx.restore();}}
 if(layer==='coverage'&&$('showScanned').checked)paintScannedBoundary(ctx,world,state,xy);
 if($('showPlan').checked&&!state.predictionExecution)line(state.plan||[],'#4a2473b0',2,[6,5]);
 if(state.search?.outcome==='found'){const p=state.search.detections.at(-1)?.pointENU;if(p){const [x,y]=xy(p);ctx.strokeStyle='#d35421';ctx.lineWidth=3;ctx.beginPath();ctx.arc(x,y,9,0,Math.PI*2);ctx.stroke();ctx.fillStyle='#9f3510';ctx.font='bold 12px Segoe UI';ctx.fillText('目标确认',x+14,y-10);}}
 if(state.pose&&state.mode!=='atlas-preview'){const p=state.pose,[x,y]=xy([p.x,p.y]);ctx.save();ctx.translate(x,y);ctx.rotate(p.yaw*Math.PI/180);ctx.shadowColor='#31556644';ctx.shadowBlur=8;ctx.fillStyle='#166b92';ctx.strokeStyle='white';ctx.lineWidth=2;ctx.beginPath();ctx.moveTo(0,-11);ctx.lineTo(8,8);ctx.lineTo(0,4);ctx.lineTo(-8,8);ctx.closePath();ctx.fill();ctx.stroke();ctx.restore();ctx.font='bold 10px Segoe UI';ctx.textAlign='center';ctx.fillStyle='#204d63';ctx.fillText('UAV',x,y+25);}
 if(selected){const [x,y]=xy(selected);ctx.strokeStyle='#234e55';ctx.lineWidth=1.5;ctx.beginPath();ctx.arc(x,y,7,0,Math.PI*2);ctx.stroke();}
 ctx.restore();ctx.strokeStyle='#b5c9c1';ctx.lineWidth=1;ctx.strokeRect(l,t,r-l,b-t);
 if(world.metadata?.source==='atlas')districtView.paintRegions(ctx,xy,world.metadata.region,world.bounds);
 targetOverlay.paint(ctx,xy);
 // Scale bar remains meaningful after zoom.
 const meters=Math.pow(10,Math.floor(Math.log10(80/s))),length=meters*s;ctx.strokeStyle='#567975';ctx.lineWidth=2;ctx.beginPath();ctx.moveTo(W-125,36);ctx.lineTo(W-125+length,36);ctx.stroke();ctx.font='10px Segoe UI';ctx.textAlign='left';ctx.fillStyle='#567975';ctx.fillText(`${meters} m`,W-125,29);
}
function drawChart(){
 if(!state)return;const c=$('chart'),g=resize(c),w=c.clientWidth,h=c.clientHeight,history=state.history||[],district=!!state.fineCells||state.surfaceCoverage?.version===2;
 const pad=district?52:30,max=district?Math.max(1000,Math.ceil((history.at(-1)?.area||0)/1000)*1000):Math.max(1,state.metrics.targetArea),time=state.metrics.budget;
 g.clearRect(0,0,w,h);g.font='9px Segoe UI';g.fillStyle='#8aa09f';
 for(let i=0;i<=2;i++){const y=15+(h-pad-15)*(1-i/2);g.strokeStyle='#e9efec';g.beginPath();g.moveTo(pad,y);g.lineTo(w-10,y);g.stroke();g.fillText(district?Math.round(i*max/2).toLocaleString():i*50+'%',0,y+3);}
 if(district)g.fillText('已扫面积 / m²',0,9);
 g.beginPath();g.moveTo(pad,h-pad);for(const p of history)g.lineTo(pad+(w-pad-10)*p.t/time,15+(h-pad-15)*(1-p.area/max));
 g.strokeStyle='#139a80';g.lineWidth=2.3;g.stroke();g.lineTo(pad+(w-pad-10)*(history.at(-1)?.t||0)/time,h-pad);g.closePath();g.fillStyle='#1baf8512';g.fill();
 g.fillStyle='#809793';g.fillText('0 s',pad,h-7);g.fillText(time+' s',w-38,h-7);
}
function openReplay(data,atEnd=false){replay=validateReplay(data);replayMode=true;setWorld(replay.world);const t=atEnd?replay.metrics.elapsed:Math.round(replay.metrics.elapsed/2);$('timeline').disabled=false;$('timeline').max=replay.metrics.elapsed;$('timeline').value=t;state=replayAt(replay,t);render();$('timeLabel').textContent=`回放 ${t.toFixed(1)} s`;}
function renderBench(report){$('benchStatus').textContent=report.status==='running'?`实验进行中 · ${report.rows?.length||0}/6`:report.status==='error'?report.error:report.rows?.length?'实验已完成 · 合成场景':'尚未运行';if(!report.rows?.length)return;const tbody=$('benchRows');tbody.replaceChildren();for(const [index,r] of report.rows.entries()){const tr=document.createElement('tr');for(const value of [r.scenario==='single'?'单栋建筑':'多建筑街区',strategies[r.strategy],(r.coverage*100).toFixed(1)+'%',r.remainingArea+' m²',(r.repeatRatio*100).toFixed(1)+'%',(r.predictionFalsePositiveRate*100).toFixed(3)+'%',r.elapsed+' / '+r.budget+' s']){const td=document.createElement('td');td.textContent=value;if(r.strategy==='dynamic')td.className='best';tr.append(td);}const td=document.createElement('td'),button=document.createElement('button');button.textContent='回放';button.setAttribute('aria-label',`${r.scenario} ${r.strategy} 回放`);button.disabled=report.status==='running';button.onclick=async()=>{try{openReplay(await api('benchmark-replay?row='+index));}catch(e){toast(e.message);}};td.append(button);tr.append(td);tbody.append(tr);}}
async function refresh(full=false){if(polling||replayMode)return;polling=true;try{let next=await api(full?'world':'state');if(!next.world&&next.id!==state?.id)next=await api('world');state=next;if(next.world)setWorld(next.world);render();}catch(e){toast(e.message);}finally{polling=false;}}
async function action(name,data={}){try{await api(name,data);await refresh();}catch(e){toast(e.message);}}
$('configure').onclick=async()=>{try{replayMode=false;replay=null;const data=await api('configure',{source:$('source').value,objective:$('objective').value,taskId:$('taskId').value,syntheticAbsent:$('syntheticAbsent').checked,strategy:$('strategy').value,budget:Number($('budget').value),resolution:Number($('resolution').value),ground:Number($('ground').value),maxAltitude:Number($('maxAltitude').value)});state=data;setWorld(data.world);render();}catch(e){toast(e.message);}};
for(const button of document.querySelectorAll('[data-budget]'))button.onclick=()=>{$('budget').value=button.dataset.budget;};
$('objective').onchange=()=>{if($('objective').value==='target_search'&&$('source').value==='District01')$('source').value='Scene1';};
$('searchCompare').onclick=()=>action('search-compare');
$('followCLI').onclick=async()=>{try{replayMode=false;replay=null;state=await api('follow-cli',{});setWorld(state.world);render();}catch(e){toast(e.message);}};
$('source').onchange=async()=>{const region=$('source').value;if(!region.startsWith('Scene'))return;try{const rows=await api('task-options?region='+encodeURIComponent(region));if(rows.length&&!rows.some(r=>r.id===$('taskId').value))$('taskId').value=rows[0].id;}catch(e){toast(e.message);}};
for(const id of ['start','step','pause','stop'])$(id).onclick=()=>action(id);
$('observe').onclick=()=>action('live',{camera:$('camera').value,vehicle:$('vehicle').value,control:false});
$('fly').onclick=()=>action('live',{camera:$('camera').value,vehicle:$('vehicle').value,control:true});
$('land').onclick=()=>action('land');
$('compare').onclick=()=>action('compare');
$('liveReplay').onclick=async()=>{try{openReplay(await api(state.external?'cli-replay':'live-replay'),true);$('mapRegion').value='task';setMapView();}catch(e){toast(e.message);}};
function setMapView(){if(!world)return;const choice=$('mapRegion').value,meta=districtView.meta;let bounds=world.bounds;activityFollow=choice==='activity';
 if(choice==='activity'){view=activityBounds(world,state);$('subtitle').textContent='已扫区域与航迹 · 局部放大不改变任务范围及覆盖率';draw();return;}
 if(world.metadata?.source==='atlas'&&meta){if(choice==='overview')bounds=meta.bounds;else if(choice!=='task'&&choice!==world.metadata.region)bounds=meta.regions.find(r=>r.id===choice)?.bounds||bounds;}
 const margin=choice==='overview'?100:Math.max(4,(bounds[2]-bounds[0])*.025);view=[bounds[0]-margin,bounds[1]-margin,bounds[2]+margin,bounds[3]+margin];
 $('subtitle').textContent=`视野：${choice==='overview'?'南区 + Scene1～6':choice==='task'?'当前任务':choice} · 覆盖统计仅针对 ${world.metadata?.region||world.name} · 任务范围外保留底图`;
 draw();}
$('mapRegion').onchange=setMapView;
document.querySelectorAll('[data-layer]').forEach(button=>button.onclick=()=>{layer=button.dataset.layer;document.querySelectorAll('[data-layer]').forEach(b=>b.classList.toggle('selected',b===button));$('subtitle').textContent=layer==='semantic'?(world.metadata.groundVerified?'已知合成地面与建筑分区':world.metadata.calibrated?'地形、坡度与粗糙度校准 · 地面候选 / 非地面 / 待校准':'按高度阈值推定地面／高表面 · 非验证语义'):layer==='difficulty'?'局部高度变化与当前遮挡 · 覆盖代价启发式':'北向上 · ENU 米制坐标 · 累计覆盖与当前遮挡独立记录';draw();});
for(const id of ['showScanned','showVisible','showBlocked','showPlan','showTrail'])$(id).onchange=()=>{renderSurface();draw();};
function zoom(factor,anchor){if(!view)return;activityFollow=false;const p=anchor||[(view[0]+view[2])/2,(view[1]+view[3])/2];if((view[2]-view[0])*factor<5||(view[2]-view[0])*factor>10000)return;view=view.map((v,i)=>p[i%2]+(v-p[i%2])*factor);draw();}
$('zoomIn').onclick=()=>zoom(.75);$('zoomOut').onclick=()=>zoom(1.3);$('fit').onclick=()=>{$('mapRegion').value='task';setMapView();};
$('locate').onclick=()=>{activityFollow=false;const p=state.pose||{x:-4180,y:6370};view=[p.x-100,p.y-80,p.x+100,p.y+80];draw();};
 $('focusCoverage').onclick=()=>{$('mapRegion').value='activity';layer='coverage';document.querySelectorAll('[data-layer]').forEach(b=>b.classList.toggle('selected',b.dataset.layer===layer));$('showScanned').checked=true;setMapView();};
canvas.addEventListener('wheel',e=>{e.preventDefault();zoom(e.deltaY>0?1.15:.87,transform().world([e.offsetX,e.offsetY]));},{passive:false});
canvas.onpointerdown=e=>{drag={x:e.offsetX,y:e.offsetY,view:[...view],scale:transform().s};moved=false;canvas.setPointerCapture(e.pointerId);};
canvas.onpointermove=e=>{if(!drag)return;const dx=e.offsetX-drag.x,dy=e.offsetY-drag.y;if(Math.hypot(dx,dy)>4){moved=true;activityFollow=false;}view=drag.view.map((v,i)=>v+(i%2?dy:-dx)/drag.scale);draw();};
canvas.onpointerup=e=>{drag=null;if(!moved)inspect(transform().world([e.offsetX,e.offsetY]));};
async function inspect(p){const x=Math.floor((p[0]-world.bounds[0])/world.resolution),y=Math.floor((p[1]-world.bounds[1])/world.resolution);if(x<0||y<0||x>=world.width||y>=world.height)return;selected=p;draw();
 if(state.surfaceCoverage?.version===2){$('inspection').textContent=`E ${p[0].toFixed(1)} / N ${p[1].toFixed(1)} m。`+columnDescription(world,state,y*world.width+x);return;}
 if(world.metadata?.region==='District01'){
  try{const q=await api(`district-point?x=${p[0]}&y=${p[1]}`);if(selected!==p)return;const r=state.fineResolution,b=state.fineBounds,w=Math.round((b[2]-b[0])/r),id=Math.floor((p[1]-b[1])/r)*w+Math.floor((p[0]-b[0])/r);
   let label=state.fineCells.includes(id)?'已扫描：真实深度确认':state.fineBlocked.includes(id)?'最近观测视角被遮挡：需要换位补扫':q.label===1?'地面候选：未扫描':q.label===2?(state.surfaceCoverage?'非地面表面：尚未扫描':'非地面表面：不计地面覆盖'):'待校准：保留在待扫分母';
   if(state.surfaceCoverage&&state.fineCells.includes(id)&&state.fineBlocked.includes(id))label+='；最近观测视角被遮挡';
   $('inspection').textContent=`E ${p[0].toFixed(1)} / N ${p[1].toFixed(1)} m。${label}。0.5 m 栅格，表面高程 ${q.surface==null?'未知':q.surface.toFixed(2)+' m'}。`;
  }catch(e){toast(e.message);}return;
 }
 const i=y*world.width+x,labels=['建筑 / 非目标表面','未扫描：视场外、成像不足或尚未观测','历史已扫描：不会因之后遮挡而撤销','最近观测视场内被建筑或地形遮挡：需要换位补扫','几何未知：保留在待扫面积中'];const occluded=state.surfaceCoverage&&state.states[i]===2&&state.currentOccluded?.includes(i)?'；最近观测视角被遮挡':'';$('inspection').textContent=`E ${p[0].toFixed(1)} m / N ${p[1].toFixed(1)} m。${labels[state.states[i]]}${occluded}。表面高程 ${world.surface[i]<-9999?'未知':world.surface[i].toFixed(1)+' m'}。`;}
$('export').onclick=async()=>{try{replay=validateReplay(await api('export'));download(JSON.stringify(replay),`coverage-${state.id}.json`,'application/json');$('timeline').disabled=false;$('timeline').max=replay.metrics.elapsed;$('timeline').value=replay.metrics.elapsed;toast('任务与逐时刻覆盖已导出，可拖动时间轴回放。');}catch(e){toast(e.message);}};
$('image').onclick=()=>{canvas.toBlob(blob=>{if(!blob)return;const a=document.createElement('a'),url=URL.createObjectURL(blob);a.href=url;a.download=`coverage-map-${state.id}.png`;a.click();setTimeout(()=>URL.revokeObjectURL(url),1000);});};
$('import').onchange=async e=>{try{const f=e.target.files[0];if(!f)return;if(f.size>100*1024*1024)throw Error('回放文件超过 100 MB');replay=validateReplay(JSON.parse(await f.text()));replayMode=true;setWorld(replay.world);$('timeline').disabled=false;$('timeline').max=replay.metrics.elapsed;$('timeline').value=0;state=replayAt(replay,0);render();$('timeLabel').textContent='回放 0.0 s';}catch(e){toast(e.message);}};
$('timeline').oninput=e=>{if(!replay)return;replayMode=true;const t=Number(e.target.value);state=replayAt(replay,t);render();$('timeLabel').textContent=`回放 ${t.toFixed(1)} s`;};
$('realtime').onclick=()=>{replayMode=false;refresh(true);};
new ResizeObserver(()=>{draw();drawChart();}).observe(canvas);window.addEventListener('resize',()=>{draw();drawChart();});
if(new URLSearchParams(location.search).get('follow')==='cli'){try{await api('follow-cli',{});}catch(e){toast(e.message);}}
await refresh(true);try{renderBench(await api('benchmark'));renderSearchBench(await api('search-benchmark'));if(new URLSearchParams(location.search).get('replay')==='latest'){openReplay(await api('live-replay'),true);$('locate').click();}}catch(e){toast(e.message);}setInterval(()=>refresh(),1200);setInterval(renderSearchClock,200);

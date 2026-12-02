import {heightColor,palette} from './core.mjs';
import {MapViewport} from './viewport.mjs';
import {paintSearchCoverage,activityBounds,coverageCaption,searchReasons} from './search-coverage.mjs';
import {TargetOverlay} from './target-overlay.mjs';
const coverageEntry=document.createElement('a');coverageEntry.href='http://127.0.0.1:8770/?follow=cli';coverageEntry.target='_blank';coverageEntry.rel='noreferrer';coverageEntry.textContent='三维已知区域 / 立面与高度盲区 ↗';coverageEntry.style.cssText='display:block;padding:12px;margin-bottom:20px;background:#e3f4ed;border-radius:8px;color:#087467;font-weight:600';document.querySelector('aside').prepend(coverageEntry);
const searchControls=document.createElement('section');searchControls.innerHTML='<label><input id="followSearch" type="checkbox" checked> 显示限时搜索覆盖与航迹</label><button id="focusSearchCoverage">定位已扫区域与航迹</button><p id="searchCoverageStatus" role="status">正在读取搜索任务记录…</p><p>绿色：已建模各层均已观测 · 紫色：部分高度 / 立面已知 · 黄色：此视角遮挡 · 灰色：几何未知 · 蓝线：航迹</p>';searchControls.style.cssText='padding:12px;background:#eff7f2;border-radius:8px;margin-bottom:16px;font-size:12px;line-height:1.8';coverageEntry.after(searchControls);
import {atlasInfo,refreshAtlas,paintAtlas,atlasBounds,detailBounds,sceneRegions} from './atlas-view.mjs';
const viewport=new MapViewport(),navViewport=new MapViewport();let navManual=false;let atlasInitialized=false,atlasPoll=0;const dragState=new Map();
const $=id=>document.getElementById(id),ids=['overview','height','semantic','difficulty','coverage','navigation'];
let state={scene:null,telemetry:null,trail:[]},cells=[],index=new Map(),version=-1,busy=false,replay=null,fitBounds=null,lastCamera=0;
const maps=new Map();
let searchFeed=null,searchBusy=false,searchCameraKey='',searchAutoFocus=true;
const targetPanel=document.createElement('section');searchControls.after(targetPanel);
const targetOverlay=new TargetOverlay(targetPanel,{endpoint:'/api/search-target',referenceEndpoint:'/api/search-target-reference',changed:draw,focus:focusDatasetTarget});
function focusDatasetTarget(target){const [x,y]=target.pointENU;searchAutoFocus=false;viewport.fit([x-40,y-40,x+40,y+40]);navViewport.fit(viewport.bounds);navManual=true;atlasInitialized=true;$('follow').checked=false;draw();}
const activeSearch=()=>!replay&&$('followSearch').checked?searchFeed:null;
function focusSearch(){if(!searchFeed)return;searchAutoFocus=true;viewport.fit(activityBounds(searchFeed.world,searchFeed));navViewport.fit(viewport.bounds);navManual=true;atlasInitialized=true;$('follow').checked=false;draw();}
$('focusSearchCoverage').onclick=focusSearch;$('followSearch').onchange=()=>{$('followSearch').checked?focusSearch():draw();};
async function pollSearch(){if(searchBusy)return;searchBusy=true;try{
 const response=await fetch('/api/search-coverage',{signal:AbortSignal.timeout(5000)});if(!response.ok)throw Error('搜索覆盖接口不可用');
 const data=await response.json(),changed=data?.id!==searchFeed?.id;searchFeed=data;
 targetOverlay.update(data?.world,data);
 if(!data){$('searchCoverageStatus').textContent='暂无限时搜索记录，启动 search_main.py 后自动显示。';return;}
 const s=data.search,outcomes={found:'视觉多帧确认目标',cleared_no_detection:'达到排查标准，未发现目标',inconclusive:'未确认目标，排查未完成，不能判定无目标',searching:'正在搜索'};
 $('searchCoverageStatus').textContent=`任务 ${s?.task?.id||'—'} · ${coverageCaption(data)}。${outcomes[s?.outcome]||data.status}。${s?.reason?'停止原因：'+(searchReasons[s.reason]||s.reason)+'。':''}`;
 $('coverage').closest('article').querySelector('p').textContent=data.surfaceCoverage?.version===2?'三维分层摘要：紫色表示部分高度或立面已知；绿色只表示参考模型各层已观测。点击左侧链接查看三维表面。':'旧版二维覆盖记录，不能代表三维已知区域。';
 if((changed||searchAutoFocus)&&$('followSearch').checked&&!replay)focusSearch();else draw();
 }catch(e){$('searchCoverageStatus').textContent='搜索覆盖读取失败：'+e.message;}finally{searchBusy=false;}}
function setCells(v){cells=v;index=new Map(cells.map(c=>[`${c.ix},${c.iy}`,c]));}
function complexity(c){let low=c.z,high=c.z,n=0;for(let dx=-4;dx<=4;dx++)for(let dy=-4;dy<=4;dy++){const other=index.get(`${c.ix+dx},${c.iy+dy}`);if(other){low=Math.min(low,other.z);high=Math.max(high,other.z);n++;}}return n<4?null:Math.min(10,1+Math.floor((high-low)/4));}
function drawView(id){const el=$(id),b=el.getBoundingClientRect(),dpr=devicePixelRatio||1;el.width=Math.max(1,b.width*dpr);el.height=b.height*dpr;const ctx=el.getContext('2d');ctx.scale(dpr,dpr);const feed=activeSearch(),w=b.width,h=b.height,d=feed?feed.pose:state.telemetry;
let bounds=fitBounds||state.scene?.bounds||[-250,-250,250,250];if(atlasInitialized&&id!=='navigation')bounds=viewport.bounds;if(id==='navigation'&&navManual)bounds=navViewport.bounds;if(d&&((id!=='navigation'&&$('follow').checked)||(id==='navigation'&&!navManual))){const r=id==='navigation'?100:Number($('range').value)/2;bounds=[d.x-r,d.y-r,d.x+r,d.y+r];}const [x,y,X,Y]=bounds,s=Math.min((w-24)/(X-x),(h-35)/(Y-y)),ox=(w-(X-x)*s)/2,oy=(h-(Y-y)*s)/2,map=p=>[ox+(p[0]-x)*s,h-oy-(p[1]-y)*s];maps.set(id,{bounds:[...bounds],scale:s,inverse:p=>[(p[0]-ox)/s+x,(h-oy-p[1])/s+y]});
ctx.fillStyle='#e0e7e6';ctx.fillRect(0,0,w,h);ctx.strokeStyle='#cad7d5';ctx.lineWidth=.5;const grid=Math.max(25,Math.pow(10,Math.floor(Math.log10((X-x)/8))));for(let v=Math.ceil(x/grid)*grid;v<X;v+=grid){ctx.beginPath();ctx.moveTo(...map([v,y]));ctx.lineTo(...map([v,Y]));ctx.stroke();}for(let v=Math.ceil(y/grid)*grid;v<Y;v+=grid){ctx.beginPath();ctx.moveTo(...map([x,v]));ctx.lineTo(...map([X,v]));ctx.stroke();}
const hasAtlas=!replay&&paintAtlas(ctx,bounds,map,id);
for(const c of cells){if(feed&&id==='coverage'||hasAtlas&&id!=='coverage')continue;if(c.x+2<x||c.x>X||c.y+2<y||c.y>Y)continue;const p=map([c.x,c.y+2]);let color=`rgb(${c.color.join(',')})`;if(id==='height')color=heightColor(c.z);if(id==='difficulty'){const n=complexity(c);color=n===null?'#aab9bb':`hsl(264 40% ${90-n*6}%)`;}if(id==='coverage'){if(c.lastSession!==state.session)continue;color='#078d88';}if(id==='semantic')color=`rgb(${c.color.map(v=>Math.round(v*.5+110)).join(',')})`;ctx.fillStyle=color;ctx.fillRect(...p,Math.max(.5,2*s),Math.max(.5,2*s));}
if(feed&&id==='coverage')paintSearchCoverage(ctx,feed,map);
if(!replay){for(const region of sceneRegions()){const [rx,ry,rX,rY]=region.bounds;if(rX<x||rx>X||rY<y||ry>Y)continue;const a=map([rx,rY]),b=map([rX,ry]);ctx.save();ctx.strokeStyle=region.color;ctx.lineWidth=region.id===$('sceneSelect').value?2.5:1.2;if(region.id==='Scene6')ctx.setLineDash([6,4]);ctx.strokeRect(a[0],a[1],b[0]-a[0],b[1]-a[1]);ctx.fillStyle=region.color;ctx.font='bold 12px Segoe UI';ctx.fillText(region.id,a[0]+3,a[1]-4);ctx.restore();}}
if(id==='semantic'){ctx.fillStyle='#183e4d';ctx.font='12px Microsoft YaHei';ctx.fillText('建筑语义尚未确认',12,38);}
const trail=feed?feed.trail:state.trail;
if($('showTrail').checked&&trail?.length){ctx.beginPath();trail.forEach((p,i)=>i?ctx.lineTo(...map(p)):ctx.moveTo(...map(p)));ctx.lineWidth=2;ctx.strokeStyle='#0084b1';ctx.stroke();}
if(d){const p=map([d.x,d.y]);ctx.save();ctx.translate(...p);ctx.rotate(d.yaw*Math.PI/180);ctx.beginPath();ctx.moveTo(0,-13);ctx.lineTo(8,10);ctx.lineTo(0,5);ctx.lineTo(-8,10);ctx.closePath();ctx.fillStyle='#083e66';ctx.fill();ctx.strokeStyle='#fff';ctx.lineWidth=2;ctx.stroke();ctx.restore();}
if(feed)targetOverlay.paint(ctx,map);
ctx.fillStyle='#22474b';ctx.font='11px Segoe UI';ctx.fillText('↑ N',w-35,18);const length=Math.pow(10,Math.floor(Math.log10((X-x)/4)));ctx.fillRect(12,h-16,length*s,2);ctx.fillText(length+' m',12,h-23);if(!cells.length&&!hasAtlas){ctx.fillStyle='#365661';ctx.fillText('尚无有效深度表面数据',12,h/2);}}
function draw(){const active=document.querySelector('.expanded-map canvas');(active?[active.id]:ids).forEach(drawView);$('count').textContent=cells.length;const feed=activeSearch(),d=feed?feed.pose:state.telemetry;$('pose').textContent=d?`${d.z.toFixed(1)}m / ${d.yaw.toFixed(0)}°`:'—';$('sceneName').textContent=feed?.search?.task?.region||state.scene?.name||'等待场景';$('record').textContent=feed?.id||state.session||'等待任务';
 if(feed){$('connection').textContent=feed.externalPhase==='finished'?'搜索已结束 · 结果保留':Date.now()/1000-feed.updatedAt>45?'搜索记录连接中断':'搜索任务监控';$('status').textContent=$('searchCoverageStatus').textContent;
  $('count').textContent=feed.fineCells?.length??feed.states.filter(code=>code===2).length;$('age').textContent=feed.externalPhase==='finished'?'结果已保存':(Date.now()/1000-feed.updatedAt).toFixed(1)+'秒前';
  const key=feed.id+':'+feed.updatedAt;if(key!==searchCameraKey){searchCameraKey=key;$('camera').src='/api/search-camera.png?t='+encodeURIComponent(key);}$('cameraStatus').textContent='当前搜索任务最后保存的真实相机帧';
 }}
for(const id of ids)$(id).onclick=async e=>{if(dragState.get(id)?.moved)return;const b=$(id).getBoundingClientRect(),p=maps.get(id).inverse([e.clientX-b.left,e.clientY-b.top]),c=index.get(`${Math.floor(p[0]/2)},${Math.floor(p[1]/2)}`);$('detail').textContent=`东 ${p[0].toFixed(1)}m / 北 ${p[1].toFixed(1)}m；${c?'任务采样高程 '+c.z.toFixed(1)+'m；采样 '+c.count+' 点；用途未知':'本次任务未观测'}`;if(!replay&&atlasInfo().atlas){const q=await(await fetch(`/api/atlas/sample?version=${atlasInfo().atlas.version}&x=${p[0]}&y=${p[1]}`)).json();if(Number.isFinite(q.z))$('detail').textContent+=`；预建表面高程 ${q.z.toFixed(1)}m（${q.resolution}m 网格）`;}};
function fit(){if(!replay&&atlasBounds()){viewport.fit(atlasBounds());atlasInitialized=true;$('follow').checked=false;draw();return;}if(cells.length){let x=Infinity,y=Infinity,X=-Infinity,Y=-Infinity;
for(const c of cells){x=Math.min(x,c.x);y=Math.min(y,c.y);X=Math.max(X,c.x+2);Y=Math.max(Y,c.y+2);}fitBounds=[x-20,y-20,X+20,Y+20];viewport.fit(fitBounds);atlasInitialized=true;}$('follow').checked=false;draw();}
$('fit').onclick=fit;$('detailFit').onclick=()=>{const b=!replay&&detailBounds();if(b){viewport.fit(b);atlasInitialized=true;$('follow').checked=false;draw();}};
$('zoomIn').onclick=()=>zoomCenter(.5);$('zoomOut').onclick=()=>zoomCenter(2);
function zoomCenter(factor){const b=maps.get('overview')?.bounds||viewport.bounds;viewport.fit(b);viewport.zoom(factor,[(b[0]+b[2])/2,(b[1]+b[3])/2]);atlasInitialized=true;$('follow').checked=false;draw();}
for(const id of ['follow','range','showTrail'])$(id).oninput=()=>{if(id==='follow'&&$('follow').checked)navManual=false;draw();};
$('export').onclick=async()=>{try{const feed=activeSearch();if(feed&&feed.externalPhase!=='finished')throw Error('搜索进行中，请结束后导出完整任务记录');const response=replay?null:await fetch(feed?'/api/search-export':'/api/export');if(response&&!response.ok)throw Error('任务记录尚未准备好');const data=replay||await response.json();const url=URL.createObjectURL(new Blob([JSON.stringify(data)],{type:'application/json'}));const a=document.createElement('a');a.href=url;a.download=feed?`search-${feed.id}.json`:'mission-map.json';a.click();setTimeout(()=>URL.revokeObjectURL(url),1000);}catch(e){$('detail').textContent=e.message;}};
$('replay').onchange=async e=>{try{const f=e.target.files[0];if(!f)return;if(f.size>100000000)throw Error('文件过大');const d=JSON.parse(await f.text());if(!Array.isArray(d.trail)||!Array.isArray(d.cells)||!d.trail.every(p=>p.length>=4&&p.every(Number.isFinite))||!d.cells.every(c=>['x','y','z','ix','iy'].every(k=>Number.isFinite(c[k]))&&Array.isArray(c.color)&&c.color.length===3&&c.color.every(Number.isFinite)))throw Error('不是有效的任务记录');replay=d;state=d;setCells(d.cells);$('timeline').disabled=!d.trail.length;$('timeline').max=Math.max(0,d.trail.length-1);$('timeline').value=$('timeline').max;$('connection').textContent='历史回放';$('status').textContent='轨迹按时间回放；表面地图为导出时快照，不代表历史时刻的覆盖。';$('cameraStatus').textContent='回放模式不显示历史相机帧';$('camera').removeAttribute('src');fit();}catch(e){$('status').textContent=e.message;}};
$('timeline').oninput=()=>{if(!replay?.trail.length)return;const i=Number($('timeline').value),p=replay.trail[i],prev=replay.trail[Math.max(0,i-1)];state={...replay,telemetry:{x:p[0],y:p[1],z:p[2],yaw:p[4]??Math.atan2(p[0]-prev[0],p[1]-prev[1])*180/Math.PI},trail:replay.trail.slice(0,i+1)};$('age').textContent=new Date(p[3]).toLocaleTimeString();draw();};
$('live').onclick=()=>{replay=null;version=-1;fitBounds=null;$('follow').checked=true;$('timeline').disabled=true;};
for(let i=0;i<6;i++){const row=document.createElement('div'),sw=document.createElement('i');sw.style.background=palette[i];row.append(sw,document.createTextNode(['<10m','10–20m','20–40m','40–60m','60–100m','≥100m'][i]));$('legend').append(row);}
async function poll(){if(busy||replay)return;busy=true;try{const r=await fetch('/api/state',{signal:AbortSignal.timeout(15000)});if(!r.ok)throw Error('服务不可用');const next=await r.json();if(replay)return;state=next;const initialAge=next.telemetry?Date.now()-next.telemetry.receivedAt:Infinity;$('connection').textContent=initialAge<5000?'实时连接':'等待 / 连接中断';$('age').textContent=Number.isFinite(initialAge)?(initialAge/1000).toFixed(1)+'秒前':'无数据';draw();if(Date.now()-atlasPoll>3000){atlasPoll=Date.now();await refreshAtlas(draw);const info=atlasInfo();$('atlasStatus').textContent=info.reason||(info.atlas?`${info.atlas.status==='surveyed'?'计划范围采集完成':info.atlas.status==='partial'?'部分采集失败':'正在建图'} · ${info.atlas.tiles.filter(t=>t.status==='captured').length} 块已保存`:'尚无匹配的全局地图');if(info.atlas?.detailProgress){const p=info.atlas.detailProgress;$('atlasStatus').textContent=`${info.atlas.detailScope==='District02'?'02 核心北区':info.atlas.detailScope==='District01'?'01 核心南区':'六场景'} 0.1 米采集 ${p.done}/${p.total}`+(info.atlas.status==='surveyed'?' · 采集完成':' · 进行中');}if(info.job?.error)$('atlasStatus').textContent+=' · '+info.job.error;if(info.job?.status==='packing')$('atlasStatus').textContent+=' · 正在导出打包';if(info.job?.status==='inventory')$('atlasStatus').textContent+=' · 正在读取场景范围';if(info.job?.status==='building')$('atlasStatus').textContent+=` · 建图 ${info.job.done}/${info.job.total}`;if(info.atlas){const fine=info.atlas.tiles.filter(t=>t.status==='captured');const resolution=Math.min(...fine.map(t=>t.resolution));$('atlasVersion').textContent=info.atlas.version+' · 最细 '+resolution+' 米/格';if(info.archiveReady&&info.atlas.status==='surveyed'&&info.job?.status!=='packing'){$('downloadAtlas').href='/api/atlas/download?version='+info.atlas.version;$('downloadAtlas').textContent='下载完整地图包 ZIP';}else{$('downloadAtlas').removeAttribute('href');$('downloadAtlas').textContent='地图采集 / 打包中…';}$('downloadManifest').href='/api/atlas/manifest?version='+info.atlas.version;if(!atlasInitialized){viewport.fit(info.atlas.bounds);atlasInitialized=true;}}}
if(next.version!==version){const data=await(await fetch('/api/surface',{signal:AbortSignal.timeout(30000)})).json();if(replay)return;setCells(data.cells);version=data.version;}
const age=next.telemetry?Date.now()-next.telemetry.receivedAt:Infinity;$('age').textContent=Number.isFinite(age)?(age/1000).toFixed(1)+'秒前':'无数据';$('connection').textContent=age<5000?'实时连接':'等待 / 连接中断';$('status').textContent=(next.recordingError?'记录错误：'+next.recordingError:'位置与采样后台自动保存。')+(next.storageLimitReached?' 已达20万网格上限，新增范围暂停保存。':'')+' 底图来自独立预采集并自动加载；灰色区域为无有效采样。表面高程不等于楼高，建筑用途及精确搜索覆盖仍待完善。';
if(!activeSearch()&&next.frame&&next.frame.timestamp!==lastCamera){lastCamera=next.frame.timestamp;$('camera').src='/api/camera.png?t='+lastCamera;}$('cameraStatus').textContent=next.frame?`${next.frame.camera.name} · ${next.frame.samples} 个有效采样 · ${((Date.now()-next.frame.receivedAt)/1000).toFixed(1)}秒前`:'等待有效相机数据';draw();}catch(e){$('connection').textContent='连接中断 / 正在重试';$('status').textContent='公网或本地请求失败，将自动重试：'+e.message;}finally{busy=false;}}

for(const id of ids){const canvas=$(id);canvas.style.touchAction='none';
canvas.addEventListener('wheel',e=>{e.preventDefault();const target=id==='navigation'?navViewport:viewport;const rect=canvas.getBoundingClientRect(),anchor=maps.get(id).inverse([e.clientX-rect.left,e.clientY-rect.top]);target.fit(maps.get(id).bounds);target.zoom(Math.exp(Math.max(-.5,Math.min(.5,e.deltaY*.002))),anchor);if(id==='navigation')navManual=true;atlasInitialized=true;$('follow').checked=false;draw();},{passive:false});
canvas.addEventListener('pointerdown',e=>{canvas.setPointerCapture(e.pointerId);dragState.set(id,{x:e.clientX,y:e.clientY,moved:false});});
canvas.addEventListener('pointermove',e=>{const d=dragState.get(id);if(!d||!canvas.hasPointerCapture(e.pointerId))return;const dx=e.clientX-d.x,dy=e.clientY-d.y;if(!d.moved&&Math.abs(dx)+Math.abs(dy)<3)return;d.moved=true;const target=id==='navigation'?navViewport:viewport;target.fit(maps.get(id).bounds);atlasInitialized=true;if(id==='navigation')navManual=true;target.pan(-dx/maps.get(id).scale,dy/maps.get(id).scale);d.x=e.clientX;d.y=e.clientY;$('follow').checked=false;draw();});
canvas.addEventListener('pointerup',e=>{if(canvas.hasPointerCapture(e.pointerId))canvas.releasePointerCapture(e.pointerId);});
canvas.addEventListener('pointercancel',()=>dragState.delete(id));
}
window.addEventListener('resize',draw);setInterval(poll,500);setInterval(pollSearch,1500);draw();poll();pollSearch();
for(const id of ['fit','detailFit','zoomIn','zoomOut','sceneSelect','follow','range'])$(id).addEventListener('click',()=>{searchAutoFocus=false;},true);
for(const id of ids){$(id).addEventListener('wheel',()=>{searchAutoFocus=false;},{passive:true});$(id).addEventListener('pointerdown',()=>{searchAutoFocus=false;});}
$('coverage').addEventListener('click',e=>{const feed=activeSearch();if(!feed||dragState.get('coverage')?.moved)return;e.stopImmediatePropagation();
 const rect=$('coverage').getBoundingClientRect(),p=maps.get('coverage').inverse([e.clientX-rect.left,e.clientY-rect.top]),w=feed.world;
 const x=Math.floor((p[0]-w.bounds[0])/w.resolution),y=Math.floor((p[1]-w.bounds[1])/w.resolution);
 if(x<0||y<0||x>=w.width||y>=w.height){$('detail').textContent='任务范围之外，仅显示底图。';return;}
 let code=feed.states[y*w.width+x];if(feed.fineCells){const r=feed.fineResolution,b=feed.fineBounds,width=Math.round((b[2]-b[0])/r),id=Math.floor((p[1]-b[1])/r)*width+Math.floor((p[0]-b[0])/r);code=feed.fineCells.includes(id)?2:code===2?1:code;}
 const labels=['非目标表面','尚未观测','该格参考模型各层均已观测；未建模几何仍未知','当前遮挡，尚未观测','几何未知','部分高度或立面已知，请打开三维视图查看剩余盲区'];
 $('detail').textContent=`任务 ${feed.search?.task?.id||feed.id}：E ${p[0].toFixed(1)} / N ${p[1].toFixed(1)} m。${labels[code]}。`;
},true);



// A large single-map view keeps the same world coordinates and interaction controls.
let expandedCard=null;
function expandMap(card){
 if(expandedCard){expandedCard.classList.remove('expanded-map');expandedCard.querySelector('.expand-map').textContent='放大查看';expandedCard.querySelector('.expand-map').setAttribute('aria-label',expandedCard.querySelector('.expand-map').dataset.label);}
 const next=expandedCard===card?null:card;expandedCard=next;
 if(next){next.classList.add('expanded-map');next.querySelector('.expand-map').textContent='返回多图';next.querySelector('.expand-map').setAttribute('aria-label','返回多图');}
 document.body.classList.toggle('map-expanded',!!next);requestAnimationFrame(draw);
}
for(const id of ids){const card=$(id).closest('article'),heading=card.querySelector('h2'),button=document.createElement('button');button.type='button';button.className='expand-map';button.textContent='放大查看';button.dataset.label='放大查看 '+heading.textContent;button.setAttribute('aria-label',button.dataset.label);button.onclick=()=>expandMap(card);heading.append(button);}
window.addEventListener('keydown',e=>{if(e.key==='Escape'&&expandedCard)expandMap(expandedCard);});

$('sceneSelect').onchange=()=>{const region=sceneRegions().find(r=>r.id===$('sceneSelect').value);if(!region){$('detail').textContent='六场景地图尚未接入，等待采集清单。';return;}replay=null;const [x,y,X,Y]=region.bounds;viewport.fit([x-15,y-15,X+15,Y+15]);atlasInitialized=true;$('follow').checked=false;$('detail').textContent=region.id==='District02'?'02 核心北区：16.32 平方公里；高清预采集不计入任务搜索覆盖。':region.id==='District01'?'01 核心南区：6.72 平方公里；高清预采集不计入任务搜索覆盖。':region.id==='District02'?'02 核心北区：16.32 平方公里；高清预采集不计入任务搜索覆盖。':region.id==='District01'?'01 核心南区：6.72 平方公里；高清预采集不计入任务搜索覆盖。':region.id+'：任务点包围框；不是已确认建筑用途或有效搜索覆盖范围。';draw();};


// Double-click the point of interest to open a readable 200 m local view.
for(const id of ids)$(id).ondblclick=e=>{
 const rect=$(id).getBoundingClientRect(),point=maps.get(id).inverse([e.clientX-rect.left,e.clientY-rect.top]);
 const target=id==='navigation'?navViewport:viewport;
 target.fit([point[0]-100,point[1]-100,point[0]+100,point[1]+100]);
 if(id==='navigation')navManual=true;else{atlasInitialized=true;$('follow').checked=false;}
 draw();
};

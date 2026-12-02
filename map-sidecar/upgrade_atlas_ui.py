from pathlib import Path
p=Path(__file__).parent/'public'/'app.mjs'
s=p.read_text(encoding='utf-8-sig')
s=s.replace("import {heightColor,palette} from './core.mjs';", "import {heightColor,palette} from './core.mjs';\nimport {MapViewport} from './viewport.mjs';\nimport {atlasInfo,refreshAtlas,paintAtlas,atlasBounds,detailBounds} from './atlas-view.mjs';\nconst viewport=new MapViewport();let atlasInitialized=false,atlasPoll=0;const dragState=new Map();")
s=s.replace("let bounds=fitBounds||state.scene?.bounds||[-250,-250,250,250];", "let bounds=fitBounds||state.scene?.bounds||[-250,-250,250,250];if(atlasInitialized&&id!=='navigation')bounds=viewport.bounds;")
s=s.replace("maps.set(id,{inverse:", "maps.set(id,{scale:s,inverse:")
s=s.replace("for(const c of cells){", "const hasAtlas=paintAtlas(ctx,bounds,map,id);\nfor(const c of cells){if(hasAtlas&&id!=='coverage')continue;")
s=s.replace("function fit(){if(cells.length)", "function fit(){if(atlasBounds()){viewport.fit(atlasBounds());atlasInitialized=true;$('follow').checked=false;draw();return;}if(cells.length)")
# A generic replacement above also touches fit() loop; remove rendering-only guard there.
s=s.replace("for(const c of cells){if(hasAtlas&&id!=='coverage')continue;x=", "for(const c of cells){x=")
s=s.replace("$(id).onclick=e=>{const b=", "$(id).onclick=e=>{if(dragState.get(id)?.moved)return;const b=")
s=s.replace("$('fit').onclick=fit;", "$('fit').onclick=fit;$('detailFit').onclick=()=>{const b=detailBounds();if(b){viewport.fit(b);atlasInitialized=true;$('follow').checked=false;draw();}};\n$('zoomIn').onclick=()=>zoomCenter(.5);$('zoomOut').onclick=()=>zoomCenter(2);\nfunction zoomCenter(factor){const b=atlasInitialized?viewport.bounds:(state.scene?.bounds||[-250,-250,250,250]);viewport.fit(b);viewport.zoom(factor,[(b[0]+b[2])/2,(b[1]+b[3])/2]);atlasInitialized=true;$('follow').checked=false;draw();}\n")
s=s.replace("state=next;if(next.version", "state=next;if(Date.now()-atlasPoll>3000){atlasPoll=Date.now();await refreshAtlas(draw);const info=atlasInfo();$('atlasStatus').textContent=info.reason||(info.atlas?`${info.atlas.status} · ${info.atlas.tiles.filter(t=>t.status==='captured').length} 块已保存`:'尚无匹配的全局地图');if(info.job?.status==='building')$('atlasStatus').textContent+=` · 建图 ${info.job.done}/${info.job.total}`;if(info.atlas){$('atlasVersion').textContent=info.atlas.version;$('downloadAtlas').href='/api/atlas/download?version='+info.atlas.version;$('downloadManifest').href='/api/atlas/manifest?version='+info.atlas.version;if(!atlasInitialized){viewport.fit(info.atlas.bounds);atlasInitialized=true;}}}\nif(next.version")
s=s.replace("' 当前地图仅包含实际观测表面；全城建筑轮廓、用途标签和精确地面搜索覆盖尚未完成。'", "' 底图来自独立预采集并自动加载；灰色区域为无有效采样。表面高程不等于楼高，建筑用途及精确搜索覆盖仍待完善。'")
s=s.replace("window.addEventListener('resize',draw);", """
for(const id of ids){const canvas=$(id);canvas.style.touchAction='none';
canvas.addEventListener('wheel',e=>{e.preventDefault();if(id==='navigation')return;const rect=canvas.getBoundingClientRect(),anchor=maps.get(id).inverse([e.clientX-rect.left,e.clientY-rect.top]);const top=maps.get(id).inverse([0,0]),bottom=maps.get(id).inverse([rect.width,rect.height]);viewport.fit([top[0],bottom[1],bottom[0],top[1]]);viewport.zoom(Math.exp(Math.max(-.5,Math.min(.5,e.deltaY*.002))),anchor);atlasInitialized=true;$('follow').checked=false;draw();},{passive:false});
canvas.addEventListener('pointerdown',e=>{if(id==='navigation')return;canvas.setPointerCapture(e.pointerId);dragState.set(id,{x:e.clientX,y:e.clientY,moved:false});});
canvas.addEventListener('pointermove',e=>{const d=dragState.get(id);if(!d||!canvas.hasPointerCapture(e.pointerId))return;const dx=e.clientX-d.x,dy=e.clientY-d.y;if(!d.moved&&Math.abs(dx)+Math.abs(dy)<3)return;d.moved=true;if(!atlasInitialized){viewport.fit(state.scene?.bounds||[-250,-250,250,250]);atlasInitialized=true;}viewport.pan(-dx/maps.get(id).scale,dy/maps.get(id).scale);d.x=e.clientX;d.y=e.clientY;$('follow').checked=false;draw();});
canvas.addEventListener('pointerup',e=>{if(canvas.hasPointerCapture(e.pointerId))canvas.releasePointerCapture(e.pointerId);});
canvas.addEventListener('pointercancel',()=>dragState.delete(id));
}
window.addEventListener('resize',draw);""")
p.write_text(s,encoding='utf8')
p=Path(__file__).parent/'public'/'index.html';s=p.read_text(encoding='utf-8-sig')
s=s.replace('城市搜索 · 实时地图','城市搜索 · 全局地图')
s=s.replace('<h2>真实数据链路</h2>','<h2>全局地图缓存</h2><p id="atlasStatus">检查已保存地图…</p><p id="atlasVersion" class="muted"></p><a id="downloadAtlas">下载完整地图包 ZIP</a><br><a id="downloadManifest">下载地图清单 JSON</a><h2 style="margin-top:20px">实时连接</h2>')
s=s.replace('查看已观测范围','查看整个场景')
s=s.replace('<label><input id="follow" type="checkbox" checked>', '<button id="detailFit">查看主要建筑区</button><div style="display:flex;gap:8px"><button id="zoomIn">＋ 放大</button><button id="zoomOut">－ 缩小</button></div><p class="muted">滚轮缩放 · 按住拖动 · 各主图同步视野</p><label><input id="follow" type="checkbox">')
s=s.replace('真实 RGBD 投影 · 道路矢量尚未提取','预建 RGBD 全局底图 · 道路矢量待提取').replace('青色：有真实深度采样 · 非地面有效搜索覆盖','底图：预先已知 · 青色：本次任务观测')
p.write_text(s,encoding='utf8')

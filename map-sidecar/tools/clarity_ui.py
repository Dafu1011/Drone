from pathlib import Path
p=Path(__file__).resolve().parents[1]/'public/atlas-view.mjs';s=p.read_text(encoding='utf8')
s=s.replace("'district-overview'].includes(tile.kind)","'district-overview','display-detail'].includes(tile.kind)")
s=s.replace("const img=getImage(tile,layer);", "if(tile.kind==='display-detail'&&scale*(devicePixelRatio||1)<.5)continue;const img=getImage(tile,layer);")
p.write_text(s,encoding='utf8')
p=p.parent/'app.mjs';s=p.read_text(encoding='utf8')
s+='''
// Double-click the point of interest to open a readable 200 m local view.
for(const id of ids)$(id).ondblclick=e=>{
 const rect=$(id).getBoundingClientRect(),point=maps.get(id).inverse([e.clientX-rect.left,e.clientY-rect.top]);
 const target=id==='navigation'?navViewport:viewport;
 target.fit([point[0]-100,point[1]-100,point[0]+100,point[1]+100]);
 if(id==='navigation')navManual=true;else{atlasInitialized=true;$('follow').checked=false;}
 draw();
};
'''
p.write_text(s,encoding='utf8')
p=p.parent/'index.html';s=p.read_text(encoding='utf8').replace('滚轮缩放 · 按住拖动 · 各主图同步视野','双击位置查看 200 米细节 · 滚轮缩放 · 按住拖动')
p.write_text(s,encoding='utf8')

from pathlib import Path
p=Path('map-sidecar/public/app.mjs');s=p.read_text(encoding='utf8');s+='''
// A large single-map view keeps the same world coordinates and interaction controls.
let expandedCard=null;
function expandMap(card){
 if(expandedCard){expandedCard.classList.remove('expanded-map');expandedCard.querySelector('.expand-map').textContent='放大查看';}
 const next=expandedCard===card?null:card;expandedCard=next;
 if(next){next.classList.add('expanded-map');next.querySelector('.expand-map').textContent='返回多图';}
 document.body.classList.toggle('map-expanded',!!next);requestAnimationFrame(draw);
}
for(const id of ids){const card=$(id).closest('article'),heading=card.querySelector('h2'),button=document.createElement('button');button.type='button';button.className='expand-map';button.textContent='放大查看';button.setAttribute('aria-label','放大查看 '+heading.textContent);button.onclick=()=>expandMap(card);heading.append(button);}
window.addEventListener('keydown',e=>{if(e.key==='Escape'&&expandedCard)expandMap(expandedCard);});
'''
s=s.replace("if(info.atlas){$('atlasVersion').textContent=info.atlas.version;", "if(info.atlas){const fine=info.atlas.tiles.filter(t=>t.status==='captured');const resolution=Math.min(...fine.map(t=>t.resolution));$('atlasVersion').textContent=info.atlas.version+' · 最细 '+resolution+' 米/格';")
p.write_text(s,encoding='utf8')
p=Path('map-sidecar/public/style.css');s=p.read_text(encoding='utf8');s+='''
.views h2{display:flex;align-items:center;justify-content:space-between;gap:8px;letter-spacing:0}
.expand-map{width:auto;flex-shrink:0;font-size:12px;padding:5px 8px;margin:0;text-align:center}
.map-expanded{overflow:hidden}.views .expanded-map{position:fixed;inset:16px;z-index:1000;box-shadow:0 0 0 100vmax #061018dd;display:flex;flex-direction:column}
.views .expanded-map canvas{flex:1;height:calc(100vh - 150px);min-height:0;border-radius:4px}
.views .expanded-map h2{font-size:18px;margin-bottom:12px}.views .expanded-map>p{margin-top:10px}
''';p.write_text(s,encoding='utf8')
p=Path('map-sidecar/public/atlas-view.mjs');s=p.read_text(encoding='utf8');s=s.replace("if(images.has(key))return images.get(key);","if(images.has(key)){const cached=images.get(key);images.delete(key);images.set(key,cached);return cached;}");s=s.replace("images.set(key,img);img.onload", "images.set(key,img);if(images.size>192)images.delete(images.keys().next().value);img.onerror=()=>images.delete(key);img.onload")
s=s.replace("for(const tile of visible){const img=getImage", "for(const tile of visible){const a=map([tile.bounds[0],tile.bounds[1]]),b=map([tile.bounds[2],tile.bounds[1]]);const scale=Math.abs(b[0]-a[0])/(tile.bounds[2]-tile.bounds[0]);if(tile.level===2&&scale<.18)continue;if(tile.level===1&&scale<.025)continue;const img=getImage")
p.write_text(s,encoding='utf8')

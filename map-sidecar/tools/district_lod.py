from pathlib import Path
p=Path(__file__).resolve().parents[1]/'public/atlas-view.mjs'
s=p.read_text(encoding='utf8').replace('images.size>192','images.size>2048')
s=s.replace('let finest=Infinity;for(const tile of visible){', "const finePixels=visible.filter(t=>['scene-detail','district-detail'].includes(t.kind)).reduce((n,t)=>n+(t.bounds[2]-t.bounds[0])*(t.bounds[3]-t.bounds[1])/(t.resolution*t.resolution),0);let finest=Infinity;for(const tile of visible){if(['scene-detail','district-detail'].includes(tile.kind)&&finePixels>24000000)continue;")
p.write_text(s,encoding='utf8')

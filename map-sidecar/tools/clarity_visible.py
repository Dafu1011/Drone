from pathlib import Path
p=Path(__file__).resolve().parents[1]/'public/app.mjs';s=p.read_text(encoding='utf8')
s=s.replace('function draw(){ids.forEach(drawView);',"function draw(){const active=document.querySelector('.expanded-map canvas');(active?[active.id]:ids).forEach(drawView);")
p.write_text(s,encoding='utf8')

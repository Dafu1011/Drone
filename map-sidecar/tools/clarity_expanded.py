from pathlib import Path
p=Path(__file__).resolve().parents[1]/'public/atlas-view.mjs';s=p.read_text(encoding='utf8')
s=s.replace('finePixels>24000000', "finePixels>(ctx.canvas?.closest?.('.expanded-map')?96000000:24000000)")
p.write_text(s,encoding='utf8')

from pathlib import Path
root=Path(__file__).resolve().parents[1]/'public'
p=root/'atlas-view.mjs';s=p.read_text(encoding='utf8')
s=s.replace("tile.kind==='scene-detail'", "['scene-detail','district-detail'].includes(tile.kind)")
s=s.replace("tile.kind!=='scene-detail'&&tile.level>=3", "!['scene-detail','district-detail','district-overview'].includes(tile.kind)&&tile.level>=3")
p.write_text(s,encoding='utf8')
p=root/'app.mjs';s=p.read_text(encoding='utf8')
s=s.replace('六场景 0.1 米采集 ${p.done}/${p.total}', "${info.atlas.detailScope==='District01'?'01 核心南区':'六场景'} 0.1 米采集 ${p.done}/${p.total}")
s=s.replace("region.id+'：任务点包围框；不是已确认建筑用途或有效搜索覆盖范围。'", "region.id==='District01'?'01 核心南区：6.72 平方公里；高清预采集不计入任务搜索覆盖。':region.id+'：任务点包围框；不是已确认建筑用途或有效搜索覆盖范围。'")
p.write_text(s,encoding='utf8')
p=root/'index.html';s=p.read_text(encoding='utf8')
s=s.replace('六场景高清定位','高清区域定位').replace('<option>Scene1</option>','<option value="District01">01 核心南区 · 全范围</option><option>Scene1</option>') if 'value="District01"' not in s else s
s=s.replace('选择 Scene1～Scene6','选择地区 / 场景')
p.write_text(s,encoding='utf8')

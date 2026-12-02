from pathlib import Path
root=Path(__file__).resolve().parents[1]
def edit(name,changes):
 p=root/name;s=p.read_text(encoding='utf8')
 for old,new in changes:
  assert old in s,(name,old)
  s=s.replace(old,new)
 p.write_text(s,encoding='utf8')
edit('build_scene_atlas.py',[
 ("p.add_argument('--district01',action='store_true');a=p.parse_args()", "p.add_argument('--district01',action='store_true');p.add_argument('--district02',action='store_true');a=p.parse_args()"),
 (' from district01 import REGION,district_plan', ' from district01 import REGION as SOUTH,district_plan\n REGION=SOUTH\n if a.district02:\n  from district02 import REGION,district_plan\n district=a.district01 or a.district02'),
 ('if a.district01 else scene_plan()', 'if district else scene_plan()'),
 ("scope='District01' if a.district01 else 'Scene1-Scene6'", "scope=REGION['id'] if district else 'Scene1-Scene6'"),
 ("if a.district01 else 'scene-detail'", "if district else 'scene-detail'"),
 ("('-v8' if a.district01 else '-v7')", "('-v9' if a.district02 else '-v8' if a.district01 else '-v7')"),
 ("('-v7' if a.district01 else '-v5')", "('-v8' if a.district02 else '-v7' if a.district01 else '-v5')"),
 ("for suffix in ['rgb.png','height.png','difficulty.png','dsm.npz','dsm.f32']:shutil.copy2(base/(t['id']+'-'+suffix),folder/(t['id']+'-'+suffix))", "for suffix in ['rgb.png','height.png','difficulty.png','dsm.npz','dsm.f32']:\n    src=base/(t['id']+'-'+suffix)\n    if src.exists():shutil.copy2(src,folder/src.name)\n    elif t.get('kind')!='district-overview':raise RuntimeError('Missing base tile '+str(src))"),
 ('regions=REGIONS+([REGION] if a.district01 else [])', 'regions=REGIONS+([SOUTH,REGION] if a.district02 else [REGION] if district else [])'),
 ("if t.get('kind')==kind and t.get('status')=='captured'", "if t.get('kind')==kind and t.get('status')=='captured' and (not district or t.get('region')==scope)"),
 ('if a.district01:', 'if district:'),
 ("'scope':'Scene1-Scene6','error'", "'error'")])
edit('ensure_atlas.py',[
 ("a.add_argument('--district01',action='store_true');args=a.parse_args()", "a.add_argument('--district01',action='store_true');a.add_argument('--district02',action='store_true');args=a.parse_args()"),
 ('    district=args.district01', "    north=args.district02 or (not args.district01 and (DATA/'atlases'/('atlas-'+fingerprint[:12]+'-v9')/'manifest.json').exists())\n    district=args.district01"),
 ("('-v8' if district else '-v7')", "('-v9' if north else '-v8' if district else '-v7')"),
 ("(['--district01'] if district else [])", "(['--district02'] if north else ['--district01'] if district else [])")])
edit('district_exports.py',[
 ('def export_district(folder):', "def export_district(folder,region=None):\n region=region or REGION\n slug=region['id'].lower();bx,by,bX,bY=region['bounds']\n width,height=round((bX-bx)/.5),round((bY-by)/.5)"),
 ("t.get('kind')=='district-detail' and", "t.get('kind')=='district-detail' and t.get('region')==region['id'] and"),
 ("out=folder/'district01'", "out=folder/slug"),
 ("(6400,4200)", '(width,height)'),
 ('(cx+6100)', '(cx-bx)'), ('(7000-cY)', '(bY-cY)'),
 ("'region':REGION", "'region':region"),
 ('[32000,21000]', '[width*5,height*5]'),
 ("'expectedAreaMeters2':6720000", "'expectedAreaMeters2':(bX-bx)*(bY-by)"),
 ('District01: original NED X=4900..7000, Y=-6100..-2900 meters.', 'Original NED bounds and district identity are recorded in index.json.'),
 ("folder/'district01.zip.tmp'", "folder/(slug+'.zip.tmp')"),
 ("'district01/'+p.name", "slug+'/'+p.name"),
 ("folder/'district01.zip'", "folder/(slug+'.zip')")])
edit('pack_atlas.py',[
 ("['Scene1-Scene6','District01']", "['Scene1-Scene6','District01','District02']"),
 ("if m.get('detailScope')=='District01':", "if m.get('detailScope') in ['District01','District02']:"),
 ('district_files=export_district(folder)', "district_files=export_district(folder)\n        if m.get('detailScope')=='District02':\n            from district02 import REGION\n            district_files+=export_district(folder,REGION)")])
edit('public/index.html',[
 ('<option value="District01">', '<option value="District02">02 核心北区 · 全范围</option><option value="District01">')])
edit('public/app.mjs',[
 ("info.atlas.detailScope==='District01'?'01 核心南区':'六场景'", "info.atlas.detailScope==='District02'?'02 核心北区':info.atlas.detailScope==='District01'?'01 核心南区':'六场景'"),
 ("region.id==='District01'?'01 核心南区", "region.id==='District02'?'02 核心北区：16.32 平方公里；高清预采集不计入任务搜索覆盖。':region.id==='District01'?'01 核心南区")])

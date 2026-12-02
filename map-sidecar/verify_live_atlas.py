import urllib.request,json,zipfile,io
from pathlib import Path
root=Path('map-sidecar/data');a=json.load(urllib.request.urlopen('http://127.0.0.1:8765/api/atlas'));m=a['atlas'];assert a['matches'] and m['status']=='surveyed' and len(m['tiles'])==63
url='http://127.0.0.1:8765/api/atlas/sample?version='+m['version']+'&x=-4500&y=8500';print('sample',urllib.request.urlopen(url).read().decode())
raw=urllib.request.urlopen('http://127.0.0.1:8765/api/atlas/download?version='+m['version']).read()
with zipfile.ZipFile(io.BytesIO(raw)) as z:
    assert z.testzip() is None
    assert all(n in z.namelist() for n in ['manifest.json','full-rgb.png','full-height.png','city-rgb.png','city-height.png'])
    print('archive bytes',len(raw),'files',len(z.namelist()))
print('map tiles',len(m['tiles']),'detail resolution',sorted(set(t['resolution'] for t in m['tiles'] if t['level'])))
print('saved bounds',m['bounds'])

(root/'atlas-validation.json').write_text(json.dumps({'version':m['version'],'status':m['status'],'matched':a['matches'],'tiles':len(m['tiles']),'archiveBytes':len(raw),'archiveIntegrity':'passed','checks':['cache scene fingerprint','prebuilt height lookup','ZIP integrity','offline preview files'],'limits':'No mission flight was commanded for this verification'},ensure_ascii=False,indent=2),encoding='utf8')

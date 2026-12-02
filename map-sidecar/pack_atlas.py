"""Create a portable, atomically replaced atlas archive."""
import json,zipfile,os
from pathlib import Path

def pack(version=None):
    root=Path(__file__).parent/'data'
    if version is None:version=json.loads((root/'atlas-current.json').read_text(encoding='utf8'))['version']
    folder=root/'atlases'/version;m=json.loads((folder/'manifest.json').read_text(encoding='utf8'))
    from atlas_previews import previews
    images=previews(folder)
    scene_files=[]
    if m.get('detailScope') in ['Scene1-Scene6','District01','District02']:
        from scene_exports import export_scenes
        scene_files=export_scenes(folder)
    if scene_files:
        scene_tmp=folder/'scenes.zip.tmp'
        with zipfile.ZipFile(scene_tmp,'w',zipfile.ZIP_DEFLATED) as z:
            for p in scene_files:z.write(p,p.relative_to(folder).as_posix())
        os.replace(scene_tmp,folder/'scenes.zip')
    district_files=[]
    if m.get('detailScope') in ['District01','District02']:
        from district_exports import export_district
        district_files=export_district(folder)
        if m.get('detailScope')=='District02':
            from district02 import REGION
            district_files+=export_district(folder,REGION)
    temporary=folder/'atlas.zip.tmp'
    with zipfile.ZipFile(temporary,'w',zipfile.ZIP_DEFLATED) as z:
        z.write(folder/'manifest.json','manifest.json')
        for image in images:z.write(image,image.name)
        for p in scene_files:z.write(p,p.relative_to(folder).as_posix())
        for p in district_files:z.write(p,p.relative_to(folder).as_posix())
        for t in m['tiles']:
            if t.get('status')!='captured':continue
            for suffix in ['rgb.png','height.png','difficulty.png','dsm.npz','dsm.f32','camera.png']:
                p=folder/(t['id']+'-'+suffix)
                if p.exists():z.write(p,p.name)
    os.replace(temporary,folder/'atlas.zip')
    return folder/'atlas.zip'
if __name__=='__main__':print(pack())

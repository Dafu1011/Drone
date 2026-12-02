"""Display-only dataset annotations. Never imported by the flight/search pipeline."""
from pathlib import Path
import math
from .search_targets import _task_record


def annotation(root,task_id,region=None):
    _,row=_task_record(Path(root).resolve(),task_id,region)
    p=row.get('target_pos')
    if not isinstance(p,list) or len(p)!=3 or any(isinstance(v,bool) or not isinstance(v,(float,int)) or not math.isfinite(v) for v in p):
        raise ValueError('Dataset target_pos must contain three finite NED coordinates')
    return dict(taskId=str(row['mission_id']),region='Scene'+str(row['scene_id']),description=row['target_text'],
                pointENU=[float(p[1]),float(p[0]),-float(p[2])],coordinateSystem='ENU_METERS',
                source='CityAVOS/data/target_information_605.json: target_pos (NED to ENU)',
                label='数据集目标标注',displayOnly=True,simulatorPresence='unverified',
                meaning='Dataset reference point, not a visual detection or proof of presence in the loaded simulator')


def reference_path(root,task_id,region=None):
    project,row=_task_record(Path(root).resolve(),task_id,region)
    path=(project/row['target_image_path']).resolve();folder=(project/'data/target_image').resolve()
    if folder not in path.parents or not path.is_file() or path.suffix.lower() not in ('.png','.jpg','.jpeg','.webp'):
        raise ValueError('Invalid dataset reference image')
    return path

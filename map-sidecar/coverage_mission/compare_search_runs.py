"""Offline run comparison. Annotation coordinates are evaluation-only, never planner input."""
import argparse
import json
from pathlib import Path
import numpy as np
from .target_annotation import annotation


def summarize(path,root):
    d=json.loads(Path(path).read_text(encoding='utf-8'));s=d['search'];m=d['metrics']
    task=s['task'];truth=annotation(root,task['id']);target=np.asarray(truth['pointENU'])
    stop=s.get('searchStoppedAt',s.get('stoppedAt'))
    if stop is None:stop=m.get('searchStoppedAt')
    if stop is None:stop=m['elapsed']
    trail=np.asarray([p for p in d.get('trail',[]) if p[3]<=stop],float)
    closest=float(np.linalg.norm(trail[:,:2]-target[:2],axis=1).min()) if len(trail) else None
    surface=d.get('surfaceCoverage',{});near=None
    if surface.get('voxelKeys'):
        keys=np.asarray(surface['voxelKeys'],dtype=np.int64);w=surface['voxelWidth'];h=surface['voxelHeight']
        z=keys//(w*h);flat=keys-z*(w*h);r=surface['voxelResolution'];zr=surface['verticalResolution'];b=d['world']['bounds']
        squared=(b[0]+(flat%w+.5)*r-target[0])**2+(b[1]+(flat//w+.5)*r-target[1])**2+((z+.5)*zr-target[2])**2
        near=int((squared<=100).sum())
    return dict(id=d['id'],record=str(Path(path).resolve()),task=task['id'],region=task['region'],
        budget=m['budget'],status=d['status'],outcome=s['outcome'],reason=s['reason'],searchStoppedAt=stop,
        elapsed=m['elapsed'],referenceArea=m['coveredArea'],referenceCoverage=m['coverage'],
        facadeArea=m.get('facadeArea'),roofGroundArea=m.get('roofGroundArea'),repeatRatio=m.get('repeatRatio'),
        surfaceVoxels=m.get('surfaceVoxels'),pathLength=m['pathLength'],
        decisions=len(d.get('decisions',[])),selectedHeights=sorted({round(x['target']['z'],1) for x in d.get('decisions',[])}),
        closestHorizontalToAnnotation=closest,observedVoxelsWithin10mOfAnnotation=near,
        searchBounds=None if not len(trail) else [trail[:,0].min(),trail[:,1].min(),trail[:,0].max(),trail[:,1].max()],
        processedFrames=s.get('processedFrames'),failedFrames=s.get('failedFrames'),detections=s.get('detections',[]),
        navigationIncidents=d.get('navigationIncidents',[]),collision=d.get('flightCollision'),landing=d.get('landing'),
        annotationUsedOnlyForOfflineEvaluation=True)


def main(argv=None):
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('records',type=Path,nargs='+');p.add_argument('--output',type=Path)
    a=p.parse_args(argv);root=Path(__file__).resolve().parents[1]
    report=dict(runs=[summarize(path,root) for path in a.records],
        limitation='Single trials do not establish statistical improvement. Reference surface coverage is not whole-scene completeness or detection probability.')
    if a.output:
        a.output.parent.mkdir(parents=True,exist_ok=True)
        a.output.write_text(json.dumps(report,ensure_ascii=False,indent=2),encoding='utf-8')
    print(json.dumps(report,ensure_ascii=False,indent=2))


if __name__=='__main__':main()

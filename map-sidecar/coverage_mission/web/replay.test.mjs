import {test} from 'node:test';
import assert from 'node:assert/strict';
import {validateReplay,replayAt} from './replay.mjs';
const data={schema:1,world:{width:3,height:1,bounds:[0,0,3,1],resolution:1,target:[1,1,1],known:[1,1,0],surface:[0,0,-99999]},
 events:[{t:1,pose:{x:0,y:0,z:20,yaw:0,pitch:-45},new:[0],visible:[0],blocked:[1],unknown:[2]},
 {t:2,pose:{x:1,y:0,z:20,yaw:0,pitch:-45},new:[1],visible:[1],blocked:[0],unknown:[2]}],
 trail:[[0,0,20,1,0,-45],[1,0,20,2,0,-45]],history:[{t:1,area:1},{t:2,area:2}],metrics:{targetArea:3},decisions:[]};
test('replay before first frame never leaks final coverage',()=>{assert.deepEqual(replayAt(validateReplay(data),0).states,[1,1,4]);});
test('replay coverage stays seen even when later occluded',()=>{assert.deepEqual(replayAt(data,2).states,[2,2,4]);assert.equal(replayAt(data,1).trail.length,1);});
test('surface replay keeps historical green and current yellow separate without future voxels',()=>{
 const d=structuredClone(data);d.surfaceCoverage={version:1,surfaceVoxels:900,voxelKeys:[99]};d.currentOccluded=[0];d.events[0].surfaceVoxels=10;d.events[1].surfaceVoxels=20;
 const first=replayAt(validateReplay(d),1),last=replayAt(d,2),empty=replayAt(d,0);
 assert.deepEqual(first.currentOccluded,[1]);assert.equal(first.metrics.surfaceVoxels,10);assert.deepEqual(first.surfaceCoverage.voxelKeys,[]);
 assert.deepEqual(last.currentOccluded,[0]);assert.equal(last.states[0],2);assert.equal(empty.metrics.surfaceVoxels,0);assert.deepEqual(empty.currentOccluded,[]);
});
test('replay distance and outcome do not leak the completed flight',()=>{assert.equal(replayAt(data,1).metrics.pathLength,0);assert.equal(replayAt(data,2).metrics.pathLength,1);assert.notEqual(replayAt({...data,reason:'returned_home'},1).reason,'returned_home');});
test('invalid indices and out-of-order timestamps are rejected',()=>{const bad=structuredClone(data);bad.events[1].new=[3];assert.throws(()=>validateReplay(bad));bad.events[1].new=[1];bad.events[1].t=0;assert.throws(()=>validateReplay(bad));});
test('district replay uses fine observed area and never paints a whole coarse cell',()=>{
 const d=structuredClone(data);Object.assign(d,{fineCells:[0,1,5],fineBounds:[0,0,3,1],fineResolution:.5});d.metrics.targetArea=2.75;
 d.events[0].fineNew=[0];d.events[0].fineVisible=[0];d.events[1].fineNew=[1,5];d.events[1].fineVisible=[1,5];
 const first=replayAt(validateReplay(d),1);assert.deepEqual(first.fineCells,[0]);assert.equal(first.metrics.coveredArea,.25);assert.equal(first.metrics.remainingArea,2.5);
 assert.equal(replayAt(d,2).metrics.coveredArea,.75);assert.deepEqual(replayAt(d,0).fineCells,[]);
 d.events[0].fineNew=[12];assert.throws(()=>validateReplay(d));
});
test('target search replay hides future detections and clearance',()=>{
 const d=structuredClone(data);d.search={outcome:'found',reason:'confirmed',stoppedAt:2,history:[{t:1,valid:true,inspected:1,reviewed:0},{t:2,valid:true,inspected:2,reviewed:1}],detections:[{t:2,pointENU:[1,0,0]}],inspectedCells:[0,1],reviewedCells:[0],detectionSeconds:3};
 const first=replayAt(validateReplay(d),1);assert.equal(first.search.outcome,'searching');assert.equal(first.search.stoppedAt,null);assert.equal(first.search.detections.length,0);assert.deepEqual(first.search.inspectedCells,[]);assert.equal(first.search.inspectedCoverage,1/3);assert.equal(first.metrics.observedFrames,1);assert.equal(first.search.detectionSeconds,null);
 const end=replayAt(d,2);assert.equal(end.search.outcome,'found');assert.equal(end.search.detections.length,1);
});
test('saved-route replay keeps native blue and measured deltas without predicting green',()=>{
 const d=structuredClone(data);d.world.target=[1,1,0];d.world.known=[1,1,1];d.predictionExecution={sourceId:'saved-1',completedFrames:2};d.referencePlan=[[0,0,20],[2,0,20]];
 d.events[0].blue=[2];d.events[0].executedFrames=1;d.events[1].blue=[2];d.events[1].executedFrames=2;
 const first=replayAt(validateReplay(d),1),last=replayAt(d,2);
 assert.deepEqual(first.states,[2,3,6]);assert.equal(first.metrics.coveredArea,1);assert.equal(first.predictionExecution.completedFrames,1);
 assert.deepEqual(last.states,[2,2,6]);assert.deepEqual(last.currentOccluded,[0]);assert.equal(last.metrics.coveredArea,2);
 assert.deepEqual(first.referencePlan,d.referencePlan);assert.deepEqual(replayAt(d,0).states,[1,1,0]);
 d.events[0].blue=[3];assert.throws(()=>validateReplay(d));
});

import {test} from 'node:test';
import assert from 'node:assert/strict';
import {faceGeometry,decodeVoxel,columnDescription,faceColor} from './surface-view.mjs';
import {replayAt,validateReplay} from './replay.mjs';
import {heightSummaryStates,underlayerEvidence,coverageColor} from './coverage-display.mjs';
const w={width:1,height:1,bounds:[0,0,1,1],resolution:1,target:[1],known:[1],surface:[10],surfaceModel:{version:2,count:3,stride:4,faces:[0,0,10,0,0,3,5,1,0,5,0,0]}};
const pose={x:0,y:-10,z:20,yaw:0,pitch:-20};
const e=(t,face,voxel)=>({t,pose,new:[],visible:[],blocked:[],unknown:[],faceNew:[face],faceVisible:[face],faceOccluded:[1],voxelNew:[voxel]});
const d={schema:1,world:w,events:[e(1,0,160),e(2,1,80)],surfaceCoverage:{version:2,voxelWidth:2,voxelHeight:2,voxelResolution:.5,verticalResolution:.25,seenFaces:[0,1],visibleFaces:[1],occludedFaces:[1],voxelKeys:[160,80]},metrics:{targetArea:2},trail:[],history:[],decisions:[]};
test('facade geometry has vertical area; coincident XY roof and ground are distinct',()=>{assert.equal(faceGeometry(w,0).center[2],10);assert.equal(faceGeometry(w,2).center[2],0);const wall=faceGeometry(w,1);assert.equal(wall.area,1);assert.equal(wall.corners[2][2]-wall.corners[0][2],1);});
test('height-aware replay does not expose future facade, voxel or full-column green',()=>{validateReplay(d);const empty=replayAt(d,0),roof=replayAt(d,1),wall=replayAt(d,2);assert.equal(empty.metrics.coveredArea,0);assert.deepEqual(empty.surfaceCoverage.voxelKeys,[]);assert.deepEqual(roof.surfaceCoverage.seenFaces,[0]);assert.deepEqual(roof.surfaceCoverage.voxelKeys,[160]);assert.equal(roof.states[0],6);assert.equal(roof.metrics.facadeArea,0);assert.equal(wall.metrics.facadeArea,1);assert.equal(wall.metrics.coveredArea,2);assert.equal(wall.states[0],6);assert.equal(wall.metrics.unverifiedLowerArea,1);});
test('XYZ decoding keeps heights and negative elevations separate',()=>{assert.equal(decodeVoxel(w,d.surfaceCoverage,160)[2],10.125);assert.equal(decodeVoxel(w,d.surfaceCoverage,-1)[2],-.125);});
test('inspection reports unknown lower layer even after roof and wall observations',()=>{const text=columnDescription(w,replayAt(d,2),0);assert.match(text,/顶面.*已知/);assert.match(text,/下层待验证.*未观测/);});
test('invalid face IDs are rejected on import',()=>{const bad=structuredClone(d);bad.events[0].faceNew=[3];assert.throws(()=>validateReplay(bad));});
test('real points unmatched to prior faces still count as partial knowledge, not confirmed tops',()=>{const s={...d.surfaceCoverage,seenFaces:[]};assert.deepEqual(heightSummaryStates(w,{states:[1],surfaceCoverage:s}),[5]);assert.deepEqual(heightSummaryStates(w,{states:[2],surfaceCoverage:s}),[2]);});
test('camera-only validation replay never invents a drone position or trajectory',()=>{const replay=replayAt({...d,cameraOnly:true},2);assert.equal(replay.pose,null);assert.deepEqual(replay.trail,[]);});
test('full Scene2-sized replay does not exceed the JavaScript argument limit',()=>{const large=structuredClone(d),n=360*360;Object.assign(large.world,{width:360,height:360,bounds:[0,0,360,360],target:Array(n).fill(1),known:Array(n).fill(1),surface:Array(n).fill(0)});const state=replayAt(validateReplay(large),1);assert.equal(state.states.length,n);assert.equal(state.states[0],6);});

test('blue requires an observed top in the same column; wall evidence is insufficient',()=>{
 assert.deepEqual(underlayerEvidence(w,[]),{lowerUnseenFaces:[],underlayerColumns:[]});
 assert.deepEqual(underlayerEvidence(w,[1]),{lowerUnseenFaces:[],underlayerColumns:[]});
 assert.deepEqual(underlayerEvidence(w,[0]),{lowerUnseenFaces:[2],underlayerColumns:[0]});
 assert.deepEqual(underlayerEvidence(w,[0,2]),{lowerUnseenFaces:[],underlayerColumns:[]});
 const other={...w,width:2,surfaceModel:{...w.surfaceModel,faces:[0,0,10,0,0,3,5,1,1,5,0,0]}};
 assert.deepEqual(underlayerEvidence(other,[0]).underlayerColumns,[]);
});
test('blue replay is recomputed, clears after lower confirmation, and does not add covered area',()=>{
 const full=structuredClone(d);full.events.push(e(3,2,0));full.surfaceCoverage={...full.surfaceCoverage,seenFaces:[0,1,2],lowerUnseenFaces:[],underlayerColumns:[]};
 assert.deepEqual(replayAt(full,0).surfaceCoverage.lowerUnseenFaces,[]);
 const partial=replayAt(full,1);assert.equal(partial.states[0],6);assert.deepEqual(partial.surfaceCoverage.lowerUnseenFaces,[2]);assert.equal(partial.metrics.coveredArea,1);
 const done=replayAt(full,3);assert.equal(done.states[0],2);assert.deepEqual(done.surfaceCoverage.lowerUnseenFaces,[]);assert.equal(done.metrics.coveredArea,2);
 const future=structuredClone(d);future.surfaceCoverage.lowerUnseenFaces=[2];future.surfaceCoverage.underlayerColumns=[0];assert.deepEqual(replayAt(future,0).surfaceCoverage.underlayerColumns,[]);
});
test('3D upper green and lower blue are independent; blue overrides yellow only for unseen lower hypothesis',()=>{
 assert.deepEqual(faceColor(0,true,false),[0,.65,.43]);
 assert.deepEqual(faceColor(5,false,true,true),[.15,.49,.9]);
 assert.deepEqual(faceColor(5,true,false,true),[0,.65,.43]);
 assert.deepEqual(faceColor(3,false,true),[.97,.73,.22]);
 assert.deepEqual(coverageColor(6),[38,126,230,180]);
});

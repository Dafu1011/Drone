import {test} from 'node:test';
import assert from 'node:assert/strict';
import {activityBounds,scannedGrid,coverageCaption,paintCurrentOcclusion} from './coverage-display.mjs';
test('fit small observed area, never the unknown extent or synthetic disk',()=>{
 const world={bounds:[-4000,5000,-3000,6000],width:1000,height:1000,resolution:1},states=Array(1000000).fill(4);
 states[10001]=2;states[10002]=2;const state={states,pose:{x:-3998,y:5010},trail:[]};
 const before=states.slice(),b=activityBounds(world,state);assert.equal(b[2]-b[0],60);assert.equal(b[3]-b[1],60);
 assert.deepEqual(scannedGrid(world,state).ids,[10001,10002]);assert.deepEqual(states,before);
});
test('fine cells fit their measured extent rather than the coarse mask',()=>{
 const world={bounds:[0,0,1000,1000],width:1,resolution:1000};
 const state={states:[2],fineBounds:[0,0,1000,1000],fineResolution:.5,fineCells:[0,1]};
 assert.deepEqual(activityBounds(world,state),[-29.5,-29.75,30.5,30.25]);
});
test('caption keeps tiny coverage readable and unknown area in remaining area',()=>{
 const text=coverageCaption({search:{task:{region:'Scene3'}},metrics:{coveredArea:143,targetArea:84843,remainingArea:84700,unknownArea:43686}});
 assert.match(text,/0\.169%/);assert.match(text,/84,700/);assert.match(text,/43,686/);
});
test('current yellow overlays past green at the actual fine-cell size',()=>{
 const rectangles=[],ctx={save(){},restore(){},fillRect(...v){rectangles.push(v);},beginPath(){},moveTo(){},lineTo(){},stroke(){}};
 const world={bounds:[0,0,10,10],width:1,resolution:10};
 const state={surfaceCoverage:{},states:[2],currentOccluded:[0],fineCells:[21],fineBounds:[0,0,10,10],fineResolution:.5,fineBlocked:[21]};
 paintCurrentOcclusion(ctx,world,state,([x,y])=>[x*10,-y*10]);
 assert.deepEqual(rectangles,[[5,-10,5,5]]);assert.deepEqual(state.fineCells,[21]);
});
test('current occlusion does not paint yellow over an upper-seen lower-unseen blue column',()=>{
 const rectangles=[],ctx={save(){},restore(){},fillRect(...v){rectangles.push(v);},beginPath(){},moveTo(){},lineTo(){},stroke(){}};
 const world={bounds:[0,0,2,1],width:2,resolution:1};
 paintCurrentOcclusion(ctx,world,{surfaceCoverage:{version:2},states:[6,3],currentOccluded:[0,1]},([x,y])=>[x,y]);
 assert.deepEqual(rectangles,[[1,1,1,-1]]);
});
test('saved-route measured ground can retain current yellow without claiming a 3D surface model',()=>{
 const rectangles=[],ctx={save(){},restore(){},fillRect(...v){rectangles.push(v);},beginPath(){},moveTo(){},lineTo(){},stroke(){}};
 const world={bounds:[0,0,2,1],width:2,resolution:1};
 paintCurrentOcclusion(ctx,world,{predictionExecution:{scene:'Scene3'},states:[2,6],currentOccluded:[0,1]},([x,y])=>[x,y]);
 assert.deepEqual(rectangles,[[0,1,1,-1]]);
 assert.match(coverageCaption({predictionExecution:{scene:'Scene3'},metrics:{coveredArea:1,targetArea:2,remainingArea:1}}),/Scene3 · 实测候选地面/);
});

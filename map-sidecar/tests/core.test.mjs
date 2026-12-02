import test from 'node:test';import assert from 'node:assert/strict';
import {blocked,Coverage,validateScene,heightColor,difficulty} from '../public/core.mjs';
import {demoScene} from '../public/demo.mjs';
const building={id:'b',polygon:[[10,-5],[20,-5],[20,5],[10,5]],height:30};
const blank={id:'test',coordinateSystem:'ENU_METERS',bounds:[-50,-50,50,50],buildings:[]};
const drone={x:0,y:0,z:30,cameraYaw:0,cameraMode:'nadir',hfov:60,imageWidth:1280,imageHeight:960,coverageReady:true,timestamp:1000};
test('sample scene validates; rejects unknown CRS, duplicate IDs and negative heights',()=>{assert.equal(validateScene(demoScene()).id,'demo-city-v1');assert.throws(()=>validateScene({...blank,coordinateSystem:'NED'}));const s=demoScene();s.buildings.push(s.buildings[0]);assert.throws(()=>validateScene(s));const v=demoScene();v.buildings[0].height=-1;assert.throws(()=>validateScene(v));});
test('height thresholds and unknown height',()=>{assert.notEqual(heightColor(9),heightColor(10));assert.equal(heightColor(null),'#9aa8b5');});
test('building occludes ground but low building permits ray above roof',()=>{assert.equal(blocked([0,0,40],[30,0],[building]),true);assert.equal(blocked([0,0,100],[30,0],[{...building,height:10}]),false);assert.equal(blocked([0,0,40],[30,20],[building]),false);});
test('ground under roof and unknown height are not marked visible',()=>{assert.equal(blocked([15,0,100],[15,0],[building]),true);assert.equal(blocked([0,0,100],[30,0],[{...building,height:null}]),true);});
test('coverage requires time, ignores duplicates and refuses uncalibrated input',()=>{const c=new Coverage(blank);c.update({...drone,coverageReady:false});assert.equal(c.cells.size,0);c.update(drone);assert.ok(c.cells.size>0);assert.ok([...c.cells.values()].every(c=>c.state===1));c.update({...drone,timestamp:1500});c.update({...drone,timestamp:1500});assert.ok([...c.cells.values()].every(c=>c.state===1));c.update({...drone,timestamp:2000});assert.ok([...c.cells.values()].every(c=>c.state===2));});
test('coverage cells stay within map boundaries',()=>{const c=new Coverage({...blank,bounds:[0,0,13,13]});c.update({...drone,x:5,y:5});assert.ok([...c.cells.values()].every(v=>v.x>=0&&v.y>=0&&v.x+5<=13&&v.y+5<=13));});
test('difficulty is bounded and responds to density',()=>{assert.equal(difficulty([0,0],[]),1);assert.ok(difficulty([0,0],Array(100).fill(building))<=10);assert.ok(difficulty([0,0],[building,building,building])>1);});


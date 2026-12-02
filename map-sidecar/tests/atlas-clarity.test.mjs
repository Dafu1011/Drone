import test from 'node:test';
import assert from 'node:assert/strict';
import {refreshAtlas,paintAtlas} from '../public/atlas-view.mjs';
test('medium zoom loads quarter-meter imagery when native tiles exceed memory budget',async()=>{
 const requests=[];globalThis.devicePixelRatio=1;
 globalThis.Image=class{complete=false;naturalWidth=0;set src(s){requests.push(s);}};
 const tiles=[];
 for(let i=0;i<9;i++){
  const bounds=[(i%3)*200,Math.floor(i/3)*200,(i%3)*200+240,Math.floor(i/3)*200+240];
  tiles.push({id:'native'+i,bounds,status:'captured',resolution:.1,kind:'district-detail',level:6});
  tiles.push({id:'display'+i,bounds,status:'captured',resolution:.25,kind:'display-detail',level:5.5});
 }
 globalThis.fetch=async()=>({ok:true,json:async()=>({atlas:{version:'test',tiles}})});
 await refreshAtlas(()=>{});
 paintAtlas({},[0,0,640,640],p=>[p[0]*2,p[1]*2],'overview');
 assert.equal(requests.length,9);assert.ok(requests.every(s=>s.includes('id=display')));
 requests.length=0;
 paintAtlas({canvas:{closest:()=>({})}},[0,0,640,640],p=>[p[0]*2,p[1]*2],'overview');
 assert.equal(requests.length,9);assert.ok(requests.every(s=>s.includes('id=native')));
});

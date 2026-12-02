import {test} from 'node:test';import assert from 'node:assert/strict';import {mkdtemp,readFile,readdir,rm} from 'node:fs/promises';import {tmpdir} from 'node:os';import {join} from 'node:path';import {createRuntime} from '../server.mjs';
test('live persistence, deduplication, reset sessions, scene guard and surface caching',async()=>{
 const dir=await mkdtemp(join(tmpdir(),'map-runtime-'));const runtime=createRuntime({directory:dir,port:18765});await runtime.ready;await new Promise(r=>runtime.server.listen(18765,'127.0.0.1',r));
 const post=(path,value)=>fetch('http://127.0.0.1:18765/api/'+path,{method:'POST',headers:{'Content-Type':'application/json'},body:JSON.stringify(value)});
 try{
 const scene={id:'test',coordinateSystem:'ENU_METERS',bounds:[-100,-100,100,100],buildings:[]};assert.equal((await post('scene',scene)).status,200);
 const d={sceneId:'test',x:0,y:0,z:10,yaw:45,timestamp:1000,simTimestamp:100};
 assert.equal((await post('telemetry',{...d,sceneId:'wrong'})).status,400);
 const a=await(await post('telemetry',d)).json();await post('telemetry',d);
 const lines=(await readFile(join(dir,'records',a.session,'telemetry.jsonl'),'utf8')).trim().split('\n');assert.equal(lines.length,1);
 await post('frame',{sceneId:'test',timestamp:1000,points:[[2,3,4,10,20,30]],camera:{name:'test'}});await runtime.flush();
 const surf=JSON.parse(await readFile(join(dir,'data','surface.json'),'utf8'));assert.equal(surf.cells.length,1);assert.equal(surf.cells[0].z,4);
 const b=await(await post('telemetry',{...d,simTimestamp:1})).json();assert.notEqual(a.session,b.session);assert.equal((await readdir(join(dir,'records'))).length,2);
 }finally{await new Promise(r=>runtime.server.close(r));await rm(dir,{recursive:true,force:true});}
});

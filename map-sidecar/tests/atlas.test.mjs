import {test} from 'node:test';
import assert from 'node:assert/strict';
import {mkdtemp,mkdir,writeFile,rm} from 'node:fs/promises';
import {tmpdir} from 'node:os';
import {join} from 'node:path';
import {MapViewport} from '../public/viewport.mjs';
import {loadAtlas} from '../atlas-store.mjs';
import {createRuntime} from '../server.mjs';
test('map zoom preserves cursor position and pan translates every boundary',()=>{
 const v=new MapViewport([0,0,100,200]);v.zoom(.5,[25,50]);assert.deepEqual(v.bounds,[12.5,25,62.5,125]);v.pan(-10,20);assert.deepEqual(v.bounds,[2.5,45,52.5,145]);v.zoom(1e-9,[0,0]);assert.equal(v.bounds[2]-v.bounds[0],10);
});
test('saved atlas loads without mission frames, rejects a different world, and exposes raw height',async()=>{
 const dir=await mkdtemp(join(tmpdir(),'atlas-test-'));let runtime;
 try{
  const data=join(dir,'data'),version='atlas-123456789abc-v2',folder=join(data,'atlases',version);await mkdir(folder,{recursive:true});
  const scene={id:'city',fingerprint:'abc',coordinateSystem:'ENU_METERS',bounds:[0,0,10,10],buildings:[]};
  const m={version,sceneId:'city',fingerprint:'abc',status:'surveyed',tiles:[{id:'detail-0-0',bounds:[0,0,8,8],resolution:4,level:1,status:'captured'}]};
  await writeFile(join(data,'scene.json'),JSON.stringify(scene));await writeFile(join(data,'atlas-current.json'),JSON.stringify(m));await writeFile(join(folder,'manifest.json'),JSON.stringify(m));
  const b=Buffer.alloc(16);[12,24,36,NaN].forEach((v,i)=>b.writeFloatLE(v,i*4));await writeFile(join(folder,'detail-0-0-dsm.f32'),b);
  assert.equal((await loadAtlas(data,scene)).matches,true);assert.equal((await loadAtlas(data,{...scene,fingerprint:'other'})).atlas,null);assert.equal((await loadAtlas(data,{...scene,fingerprint:undefined})).atlas,null);
  runtime=createRuntime({directory:dir,port:18766});await runtime.ready;await new Promise(r=>runtime.server.listen(18766,'127.0.0.1',r));
  const base='http://127.0.0.1:18766';const a=await(await fetch(base+'/api/atlas')).json();assert.equal(a.atlas.status,'surveyed');
  const sample=await(await fetch(`${base}/api/atlas/sample?version=${version}&x=1&y=7`)).json();assert.equal(sample.z,12);assert.equal(sample.resolution,4);
  const state=await(await fetch(base+'/api/state')).json();assert.equal(state.telemetry,null);
  assert.equal((await fetch(`${base}/api/atlas/tile?version=../../outside&id=x&layer=rgb`)).status,400);
 }finally{if(runtime)await new Promise(r=>runtime.server.close(r));await rm(dir,{recursive:true,force:true});}
});

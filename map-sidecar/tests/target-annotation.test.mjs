import {test} from 'node:test';
import assert from 'node:assert/strict';
import {mkdtemp,mkdir,writeFile,rm} from 'node:fs/promises';
import {tmpdir} from 'node:os';import {join} from 'node:path';
import {targetAnnotation,targetReference} from '../target-annotation.mjs';
test('original map converts dataset NED and confines reference access',async()=>{
 const folder=await mkdtemp(join(tmpdir(),'target-overlay-')),base=join(folder,'map-sidecar'),project=join(folder,'CityAVOS'),images=join(project,'data/target_image/Scene2');
 try{await mkdir(base);await mkdir(images,{recursive:true});await writeFile(join(images,'sample.png'),'image');
  const row={mission_id:'99',scene_id:'2',target_pos:[6713.2,-5336.1,-.05],target_text:'parking lot',target_image_path:'data/target_image/Scene2/sample.png'},file=join(project,'data/target_information_605.json');
  await writeFile(file,JSON.stringify([row]));const data=await targetAnnotation(base,'99','Scene2');assert.deepEqual(data.pointENU,[-5336.1,6713.2,.05]);assert.equal(data.displayOnly,true);assert.equal(data.simulatorPresence,'unverified');assert.equal((await targetReference(base,'99')).mime,'image/png');
  await assert.rejects(()=>targetAnnotation(base,'99','Scene3'));await assert.rejects(()=>targetAnnotation(base,'../99'));
  await writeFile(join(project,'outside.png'),'outside');row.target_image_path='outside.png';await writeFile(file,JSON.stringify([row]));await assert.rejects(()=>targetReference(base,'99'));
 }finally{await rm(folder,{recursive:true,force:true});}
});

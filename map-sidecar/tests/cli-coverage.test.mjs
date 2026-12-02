import {test} from 'node:test';
import assert from 'node:assert/strict';
import {mkdtemp,mkdir,writeFile,rm} from 'node:fs/promises';
import {tmpdir} from 'node:os';import {join} from 'node:path';
import {CliCoverageReader} from '../cli-coverage.mjs';
test('original map reads the exact CLI coverage and rejects path traversal',async()=>{
 const root=await mkdtemp(join(tmpdir(),'coverage-feed-'));
 try{const reader=new CliCoverageReader(root);assert.equal(await reader.state(),null);
  const base=join(root,'coverage_runs','cli-live'),folder=join(base,'record-1');await mkdir(folder,{recursive:true});
  await writeFile(join(base,'latest.json'),JSON.stringify({id:'record-1'}));
  await writeFile(join(folder,'world.json'),JSON.stringify({bounds:[0,0,4,1],width:4,height:1,resolution:1,surface:[0,0,0,0]}));
  await writeFile(join(folder,'state.json'),JSON.stringify({schema:1,id:'record-1',states:[2,1,3,4],trail:[[0,0,20,1,0]],metrics:{coveredArea:1,targetArea:4},search:{outcome:'inconclusive'},externalPhase:'finished'}));
  const data=await reader.state();assert.deepEqual(data.states,[2,1,3,4]);assert.equal(data.metrics.coveredArea,1);assert.equal(data.search.outcome,'inconclusive');assert.equal(data.world.surface,undefined);
  const replay={schema:1,id:'record-1',states:[2,1,3,4],search:{outcome:'inconclusive'}};
  await writeFile(join(folder,'replay.json'),JSON.stringify(replay));assert.deepEqual(await reader.replay(),replay);
  await writeFile(join(base,'latest.json'),JSON.stringify({id:'../../other'}));await assert.rejects(()=>reader.state(),/Invalid CLI/);
 }finally{await rm(root,{recursive:true,force:true});}
});

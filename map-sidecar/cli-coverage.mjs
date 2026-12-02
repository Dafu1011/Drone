// Read-only bridge from the search CLI's atomic snapshots to the original map.
import {readFile,stat} from 'node:fs/promises';
import {join} from 'node:path';
export class CliCoverageReader {
 constructor(base){this.base=join(base,'coverage_runs','cli-live');this.signature=null;this.cached=null;}
 async folder(){
  let index;try{index=JSON.parse(await readFile(join(this.base,'latest.json'),'utf8'));}catch(e){if(e.code==='ENOENT')return null;throw e;}
  if(!/^[A-Za-z0-9_-]{1,100}$/.test(index.id))throw Error('Invalid CLI task ID');
  return join(this.base,index.id);
 }
 async state(){
  const folder=await this.folder();if(!folder)return null;
  const file=join(folder,'state.json'),signature=folder+':'+(await stat(file)).mtimeMs;
  if(signature!==this.signature){
   const data=JSON.parse(await readFile(file,'utf8')),world=JSON.parse(await readFile(join(folder,'world.json'),'utf8'));
   if(data.schema!==1||!Array.isArray(data.states)||data.states.length!==world.width*world.height)throw Error('Invalid search coverage snapshot');
   const {bounds,width,height,resolution,metadata,name}=world;
   this.cached={id:data.id,world:{bounds,width,height,resolution,metadata,name},states:data.states,pose:data.pose,
    trail:data.trail,metrics:data.metrics,search:data.search,status:data.status,reason:data.reason,
    updatedAt:data.updatedAt,externalPhase:data.externalPhase,landing:data.landing,finalResult:data.finalResult,
    surfaceCoverage:data.surfaceCoverage,currentOccluded:data.currentOccluded,groundMetrics:data.groundMetrics,
    fineCells:data.fineCells,fineBounds:data.fineBounds,fineResolution:data.fineResolution};this.signature=signature;
  }
  return this.cached;
 }
 async camera(){const folder=await this.folder();return folder?readFile(join(folder,'camera.png')):null;}
 async replay(){const folder=await this.folder();if(!folder)throw Error('No search recording');return JSON.parse(await readFile(join(folder,'replay.json'),'utf8'));}
}

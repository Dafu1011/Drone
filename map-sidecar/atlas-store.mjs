import {readFile,readdir,stat} from 'node:fs/promises';
import {createReadStream} from 'node:fs';
const versionOK=v=>/^atlas-[a-f0-9]{12}-v[0-9]+$/.test(v);
export async function loadAtlas(data,scene){
 let atlas=null,job=null;try{atlas=JSON.parse(await readFile(data+'/atlas-current.json','utf8'));}catch{}try{job=JSON.parse(await readFile(data+'/atlas-job.json','utf8'));}catch{}
 const matches=!!atlas&&!!scene&&atlas.sceneId===scene.id&&!!scene.fingerprint&&atlas.fingerprint===scene.fingerprint;
 let archiveReady=false;if(matches)archiveReady=await stat(`${data}/atlases/${atlas.version}/atlas.zip`).then(s=>s.size>0).catch(()=>false);
 return {atlas:matches?atlas:null,job,matches,archiveReady,reason:atlas&&!matches?'地图与当前场景尚未匹配（场景指纹不同或未读取）':null};
}
export async function serveAtlas(req,res,url,data,scene){
 if(!url.pathname.startsWith('/api/atlas'))return false;
 const reply=v=>{res.setHeader('Content-Type','application/json; charset=utf-8');res.end(JSON.stringify(v));};
 if(req.method!=='GET'){res.writeHead(405).end();return true;}
 if(url.pathname==='/api/atlas'){reply(await loadAtlas(data,scene));return true;}
 if(url.pathname==='/api/atlas/versions'){
  const list=[];for(const entry of await readdir(data+'/atlases').catch(()=>[])){if(!versionOK(entry))continue;try{const m=JSON.parse(await readFile(`${data}/atlases/${entry}/manifest.json`,'utf8'));list.push({version:m.version,sceneId:m.sceneId,status:m.status,bounds:m.bounds,tiles:m.tiles.length,createdAt:m.createdAt});}catch{}}
  reply(list);return true;
 }
 const v=url.searchParams.get('version');if(!versionOK(v||'')){res.writeHead(400).end('Invalid atlas version');return true;}
 let manifest;try{manifest=JSON.parse(await readFile(`${data}/atlases/${v}/manifest.json`,'utf8'));}catch{res.writeHead(404).end('Unknown atlas');return true;}
 if(url.pathname==='/api/atlas/sample'){
  const x=Number(url.searchParams.get('x')),y=Number(url.searchParams.get('y'));
  if(!Number.isFinite(x)||!Number.isFinite(y)){res.writeHead(400).end();return true;}
  const tiles=manifest.tiles.filter(t=>t.status==='captured'&&x>=t.bounds[0]&&x<t.bounds[2]&&y>t.bounds[1]&&y<=t.bounds[3]).sort((a,b)=>b.level-a.level);
  for(const t of tiles){try{const buffer=await readFile(`${data}/atlases/${v}/${t.id}-dsm.f32`),width=Math.ceil((t.bounds[2]-t.bounds[0])/t.resolution),col=Math.floor((x-t.bounds[0])/t.resolution),row=Math.floor((t.bounds[3]-y)/t.resolution),z=buffer.readFloatLE((row*width+col)*4);if(Number.isFinite(z)){reply({x,y,z,resolution:t.resolution,tile:t.id,source:'prebuilt-atlas'});return true;}}catch{}}
  reply({x,y,z:null});return true;
 }
 if(url.pathname==='/api/atlas/manifest'){res.setHeader('Content-Disposition',`attachment; filename="${v}-manifest.json"`);reply(manifest);return true;}
 if(url.pathname==='/api/atlas/download'){
  const stream=createReadStream(`${data}/atlases/${v}/atlas.zip`);stream.on('error',()=>{if(!res.headersSent)res.writeHead(404);res.end('Atlas archive is not ready');});res.setHeader('Content-Type','application/zip');res.setHeader('Content-Disposition',`attachment; filename="${v}.zip"`);stream.pipe(res);return true;
 }
 if(url.pathname==='/api/atlas/tile'){
  const id=url.searchParams.get('id'),layer=url.searchParams.get('layer');if(!['rgb','height','difficulty'].includes(layer)||!manifest.tiles.some(t=>t.id===id&&t.status==='captured')){res.writeHead(404).end();return true;}
  res.setHeader('Content-Type','image/png');res.setHeader('Cache-Control','private, max-age=60');res.end(await readFile(`${data}/atlases/${v}/${id}-${layer}.png`));return true;
 }
 res.writeHead(404).end();return true;
}

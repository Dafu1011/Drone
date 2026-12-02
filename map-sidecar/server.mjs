import http from 'node:http';
import {serveAtlas} from './atlas-store.mjs';
import {readFile,mkdir,appendFile,writeFile,rename} from 'node:fs/promises';
import {randomUUID} from 'node:crypto';
import {fileURLToPath} from 'node:url';
import {validateScene} from './public/core.mjs';
import {CliCoverageReader} from './cli-coverage.mjs';
import {targetAnnotation,targetReference} from './target-annotation.mjs';
export function createRuntime({directory=new URL('./',import.meta.url),port=8765}={}){
 const base=typeof directory==='string'?directory:fileURLToPath(directory),data=base+'/data',records=base+'/records';
 const cliCoverage=new CliCoverageReader(base);
 let telemetry=null,scene=null,frame=null,session=null,trail=[],cells=new Map(),version=0,lastSim=null,queue=Promise.resolve(),diskError=null;
 const ready=(async()=>{await mkdir(data,{recursive:true});await mkdir(records,{recursive:true});try{scene=JSON.parse(await readFile(data+'/scene.json','utf8'));}catch{}try{const saved=JSON.parse(await readFile(data+'/surface.json','utf8'));for(const c of saved.cells||[])cells.set(`${c.ix},${c.iy}`,c);}catch{}})();
 const serialize=fn=>{const task=queue.then(fn);queue=task.catch(e=>{diskError=e.message;});return task;};
 async function atomic(path,value){await writeFile(path+'.tmp',JSON.stringify(value));await rename(path+'.tmp',path);}
 async function newSession(d){session=new Date().toISOString().replace(/[:.]/g,'-')+'-'+randomUUID().slice(0,8);await mkdir(records+'/'+session);await atomic(records+'/'+session+'/manifest.json',{session,sceneId:d.sceneId,startedAt:Date.now(),coordinateSystem:'ENU_METERS',recording:'telemetry and sampled depth surface observations',scene});trail=[];lastSim=null;}
 const files={'/':'index.html','/app.mjs':'app.mjs','/core.mjs':'core.mjs','/demo.mjs':'demo.mjs','/style.css':'style.css','/atlas-view.mjs':'atlas-view.mjs','/viewport.mjs':'viewport.mjs','/search-coverage.mjs':'search-coverage.mjs'};
 const server=http.createServer(async(req,res)=>{try{await ready;res.setHeader('Cache-Control','no-store');res.setHeader('X-Content-Type-Options','nosniff');const url=new URL(req.url,'http://localhost');
 if(!['127.0.0.1','localhost'].includes((req.headers.host||'').split(':')[0])){res.writeHead(403).end();return;}
 const json=v=>{res.setHeader('Content-Type','application/json; charset=utf-8');res.end(JSON.stringify(v));};
 if(req.method==='POST'){
  if(req.headers.origin&&req.headers.origin!==`http://127.0.0.1:${port}`&&req.headers.origin!==`http://localhost:${port}`){res.writeHead(403).end();return;}
  let body='',size=0;for await(const chunk of req){size+=chunk.length;if(size>8000000){res.writeHead(413).end();return;}body+=chunk;}
  const d=JSON.parse(body);
  if(url.pathname==='/api/scene'){validateScene(d);await serialize(async()=>{if(scene&&(scene.id!==d.id||(scene.fingerprint&&d.fingerprint&&scene.fingerprint!==d.fingerprint))){cells.clear();trail=[];telemetry=null;frame=null;session=null;lastSim=null;}scene=d;await atomic(data+'/scene.json',scene);await atomic(data+'/surface.json',{cells:[...cells.values()]});version++;});json({ok:true});return;}
  if(url.pathname==='/api/telemetry'){
   if(!['x','y','z','yaw','timestamp','simTimestamp'].every(k=>Number.isFinite(d[k]))||typeof d.sceneId!=='string')throw Error('Invalid telemetry');
   await serialize(async()=>{if(!scene||scene.id!==d.sceneId)throw Error('Scene mismatch');if(!session||(telemetry&&d.runId&&d.runId!==telemetry.runId)||lastSim!==null&&d.simTimestamp<lastSim)await newSession(d);if(lastSim!==null&&d.simTimestamp===lastSim){telemetry={...telemetry,receivedAt:Date.now()};return;}lastSim=d.simTimestamp;telemetry={...d,coverageReady:false,receivedAt:Date.now(),session};await appendFile(records+'/'+session+'/telemetry.jsonl',JSON.stringify(telemetry)+'\n');trail.push([d.x,d.y,d.z,d.timestamp,d.yaw]);if(trail.length>10000)trail.shift();});json({ok:true,session});return;
  }
  if(url.pathname==='/api/frame'){
   if(!Array.isArray(d.points)||d.points.length>25000||!Number.isFinite(d.timestamp)||!d.points.every(p=>Array.isArray(p)&&p.length===6&&p.every(Number.isFinite)&&p.slice(3).every(v=>v>=0&&v<=255)))throw Error('Invalid depth samples');
   await serialize(async()=>{if(!scene||scene.id!==d.sceneId||!session||(d.runId&&d.runId!==telemetry?.runId))throw Error('No matching active session');
    await appendFile(records+'/'+session+'/observations.jsonl',JSON.stringify({...d,image:undefined})+'\n');
    for(const [x,y,z,r,g,b] of d.points){if(Math.abs(x)>100000||Math.abs(y)>100000||Math.abs(z)>10000)continue;const ix=Math.floor(x/2),iy=Math.floor(y/2),key=`${ix},${iy}`,old=cells.get(key);if(!old&&cells.size>=200000)continue;
     const c=old||{ix,iy,x:ix*2,y:iy*2,z,minimum:z,color:[r,g,b],count:0};if(z>=c.z-.3){c.color=[r,g,b];c.z=Math.max(z,c.z);}c.minimum=Math.min(c.minimum,z);c.count++;c.lastSeen=d.timestamp;c.lastSession=session;cells.set(key,c);
    }
    frame={timestamp:d.timestamp,camera:d.camera,samples:d.points.length,receivedAt:Date.now()};
    if(d.image){const bytes=Buffer.from(d.image,'base64');if(bytes.subarray(0,8).toString('hex')!=='89504e470d0a1a0a')throw Error('Expected PNG');await writeFile(data+'/camera.png.tmp',bytes);await rename(data+'/camera.png.tmp',data+'/camera.png');}
    version++;
   });json({ok:true,cells:cells.size});return;
  }
  res.writeHead(404).end();return;
 }
 if(await serveAtlas(req,res,url,data,scene))return;
 if(req.method!=='GET'){res.writeHead(405).end();return;}
 if(url.pathname==='/api/search-coverage'){json(await cliCoverage.state());return;}
 if(url.pathname==='/api/search-target'){json(await targetAnnotation(base,url.searchParams.get('task'),url.searchParams.get('region')));return;}
 if(url.pathname==='/api/search-target-reference'){const image=await targetReference(base,url.searchParams.get('task'),url.searchParams.get('region'));res.setHeader('Content-Type',image.mime);res.end(image.bytes);return;}
 if(url.pathname==='/api/search-export'){json(await cliCoverage.replay());return;}
 if(url.pathname==='/api/search-camera.png'){try{const image=await cliCoverage.camera();if(!image){res.writeHead(404).end();return;}res.setHeader('Content-Type','image/png');res.end(image);}catch{res.writeHead(404).end();}return;}
 if(url.pathname==='/coverage-display.mjs'){res.setHeader('Content-Type','text/javascript');res.end(await readFile(new URL('./coverage_mission/web/coverage-display.mjs',import.meta.url)));return;}
 if(url.pathname==='/target-overlay.mjs'){res.setHeader('Content-Type','text/javascript');res.end(await readFile(new URL('./coverage_mission/web/target-overlay.mjs',import.meta.url)));return;}
 if(url.pathname==='/api/state'){json({scene,telemetry,frame,session,trail,version,cellCount:cells.size,recordingError:diskError,storageLimitReached:cells.size>=200000});return;}
 if(url.pathname==='/api/surface'){json({version,resolution:2,cells:[...cells.values()]});return;}
 if(url.pathname==='/api/telemetry'){json(telemetry);return;}
 if(url.pathname==='/api/export'){json({scene,session,telemetry,trail,resolution:2,cells:[...cells.values()],note:'Surface samples, not guaranteed ground search coverage'});return;}
 if(url.pathname==='/api/camera.png'){try{res.setHeader('Content-Type','image/png');res.end(await readFile(data+'/camera.png'));}catch{res.writeHead(404).end();}return;}
 const file=files[url.pathname];if(!file){res.writeHead(404).end();return;}res.setHeader('Content-Type',file.endsWith('.mjs')?'text/javascript':file.endsWith('.css')?'text/css':'text/html; charset=utf-8');res.end(await readFile(new URL('./public/'+file,import.meta.url)));
 }catch(e){res.writeHead(400,{'Content-Type':'application/json'}).end(JSON.stringify({error:e.message}));}});
 const timer=setInterval(()=>serialize(async()=>{await ready;if(version)await atomic(data+'/surface.json',{cells:[...cells.values()]});}).catch(()=>{}),10000);timer.unref();server.on('close',()=>clearInterval(timer));return {server,ready,flush:()=>serialize(()=>atomic(data+'/surface.json',{cells:[...cells.values()]}))};
}
if(process.argv[1]===fileURLToPath(import.meta.url)){const runtime=createRuntime();runtime.server.listen(8765,'127.0.0.1',()=>console.log('Live map http://127.0.0.1:8765'));for(const sig of ['SIGINT','SIGTERM'])process.on(sig,async()=>{await runtime.flush();runtime.server.close(()=>process.exit());});}






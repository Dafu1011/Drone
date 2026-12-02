import http from 'node:http';
import {createGzip} from 'node:zlib';
import {spawn} from 'node:child_process';
import {fileURLToPath} from 'node:url';
const allowed = new Set(['/', '/app.mjs', '/core.mjs', '/demo.mjs', '/style.css', '/atlas-view.mjs', '/viewport.mjs', '/api/state', '/api/surface', '/api/telemetry', '/api/export', '/api/camera.png', '/api/atlas', '/api/atlas/versions', '/api/atlas/sample', '/api/atlas/manifest', '/api/atlas/download', '/api/atlas/tile']);
export function createReadOnlyProxy(port=8765) {
 return http.createServer((req,res)=>{
  if(req.method!=='GET'){res.writeHead(405,{Allow:'GET'}).end('Read-only sharing');req.resume();return;}
  if(!req.url.startsWith('/')||req.url.startsWith('//')){res.writeHead(400).end();return;}
  let url;try{url=new URL(req.url,'http://localhost');}catch{res.writeHead(400).end();return;}
  if(!allowed.has(url.pathname)){res.writeHead(404).end();return;}
  const upstream=http.request({hostname:'127.0.0.1',port,path:url.pathname+url.search,method:'GET',headers:{host:`127.0.0.1:${port}`,accept:req.headers.accept||'*/*'}},response=>{
   const headers={...response.headers};delete headers.connection;delete headers['keep-alive'];delete headers['transfer-encoding'];
   const gzip=/\bgzip\b/.test(req.headers['accept-encoding']||'') && /application\/json|text\//.test(headers['content-type']||'') && !headers['content-encoding'];
   if(gzip){delete headers['content-length'];headers['content-encoding']='gzip';headers.vary='Accept-Encoding';}
   res.writeHead(response.statusCode,headers);response.on('error',()=>res.destroy());
   if(gzip){const zip=createGzip();zip.on('error',()=>res.destroy());response.pipe(zip).pipe(res);}else response.pipe(res);
  });
  upstream.setTimeout(120000,()=>upstream.destroy());
  upstream.on('error',()=>{if(!res.headersSent)res.writeHead(502).end('Local map unavailable');else res.destroy();});
  res.on('close',()=>upstream.destroy());upstream.end();
 });
}
async function main(){
 if(!process.argv[2])throw Error('Use Start-Share.ps1');
 const response=await fetch('http://127.0.0.1:8765/',{signal:AbortSignal.timeout(8000)});
 if(!response.ok)throw Error(`Local map returned ${response.status}. Start Run-Live.cmd first.`);
 await response.body.cancel();
 const proxy=createReadOnlyProxy();
 await new Promise((resolve,reject)=>{proxy.once('error',reject);proxy.listen(0,'127.0.0.1',resolve);});
 console.log('Read-only sharing. Keep this command open. Ctrl+C stops sharing only.');
 console.log('Anyone with the URL can view and download the map.');
 const tunnel=spawn(process.argv[2],['tunnel','--no-autoupdate','--protocol','http2','--url',`http://127.0.0.1:${proxy.address().port}`],{stdio:['ignore','pipe','pipe'],windowsHide:true});
 let stopping=false,buffer='',shown=false;
 function stop(code){if(stopping)return;stopping=true;tunnel.kill();proxy.close();proxy.closeAllConnections();process.exitCode=code;setTimeout(()=>process.exit(code),2000).unref();}
 function output(chunk){process.stdout.write(chunk);buffer=(buffer+chunk).slice(-8192);const match=buffer.match(/https:\/\/[a-z0-9-]+\.trycloudflare\.com\b/);if(match&&!shown){shown=true;console.log(`\nPUBLIC MAP URL: ${match[0]}\nKeep this terminal open. A new run gets a new URL.\n`);}}
 tunnel.stdout.on('data',output);tunnel.stderr.on('data',output);
 tunnel.on('error',e=>{console.error(e.message);stop(1);});
 tunnel.on('exit',code=>{if(!stopping){console.error('Tunnel stopped. Restart the command for a new URL.');stop(code||1);}});
 process.on('SIGINT',()=>stop(0));process.on('SIGTERM',()=>stop(0));
}
if(process.argv[1]===fileURLToPath(import.meta.url))main().catch(e=>{console.error(e.message);process.exitCode=1;});



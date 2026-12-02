import {test} from 'node:test';
import assert from 'node:assert/strict';
import http from 'node:http';
import {createReadOnlyProxy} from '../share.mjs';
const listen=s=>new Promise(r=>s.listen(0,'127.0.0.1',r));
test('public proxy rewrites Host, preserves query, blocks writes and unknown paths',async()=>{
 let requests=0;
 const origin=http.createServer((req,res)=>{requests++;res.end(JSON.stringify({host:req.headers.host,url:req.url}));});
 await listen(origin);
 const proxy=createReadOnlyProxy(origin.address().port);await listen(proxy);
 const base=`http://127.0.0.1:${proxy.address().port}`;
 try{
  const reply=await fetch(base+'/api/atlas/tile?version=test&id=abc',{headers:{Host:'public.trycloudflare.com'}});
  assert.equal(reply.status,200);
  assert.deepEqual(await reply.json(),{host:`127.0.0.1:${origin.address().port}`,url:'/api/atlas/tile?version=test&id=abc'});
  for(const method of ['POST','PUT','DELETE','PATCH'])assert.equal((await fetch(base+'/api/telemetry',{method,body:'{}'})).status,405);
  assert.equal((await fetch(base+'/private')).status,404);
  assert.equal((await fetch(base+'/api/scene')).status,404);
  assert.equal(requests,1);
 }finally{proxy.closeAllConnections();proxy.close();origin.closeAllConnections();origin.close();}
});
test('unavailable upstream produces 502',async()=>{
 const origin=http.createServer();await listen(origin);const port=origin.address().port;await new Promise(r=>origin.close(r));
 const proxy=createReadOnlyProxy(port);await listen(proxy);
 try{assert.equal((await fetch(`http://127.0.0.1:${proxy.address().port}/`)).status,502);}finally{proxy.closeAllConnections();proxy.close();}
});

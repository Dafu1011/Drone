import {createReadOnlyProxy} from './share.mjs';
import {networkInterfaces} from 'node:os';
const address=process.argv[2];
const local=Object.values(networkInterfaces()).flat().some(n=>n.family==='IPv4'&&!n.internal&&n.address===address);
if(!local){console.error('Pass a current local network IPv4 address.');process.exit(1);}
const proxy=createReadOnlyProxy();
proxy.on('error',e=>{console.error(e.message);process.exitCode=1;});
proxy.listen(8765,address,()=>console.log(`Read-only map: http://${address}:8765\nKeep this command running. Ctrl+C stops LAN sharing only.`));
for(const signal of ['SIGINT','SIGTERM'])process.on(signal,()=>{proxy.close();proxy.closeAllConnections();});

// Read-only presentation endpoint for the original Node map, independent of
// telemetry, flight planning, detection and success/absence decisions.
import {readFile,realpath} from 'node:fs/promises';
import {resolve,relative,extname} from 'node:path';
async function task(base,id,region){
 if(!/^[1-9][0-9]*$/.test(String(id)))throw Error('Invalid task ID');
 const project=resolve(base,'../CityAVOS'),rows=JSON.parse((await readFile(resolve(project,'data/target_information_605.json'),'utf8')).replace(/^\uFEFF/,''));
 const row=rows.find(r=>String(r.mission_id)===String(id));if(!row)throw Error('Unknown target task');
 if(region&&region!=='Scene'+row.scene_id)throw Error('Task does not belong to selected Scene');
 return {project,row};
}
export async function targetAnnotation(base,id,region){
 const {row}=await task(base,id,region),p=row.target_pos;
 if(!Array.isArray(p)||p.length!==3||!p.every(v=>typeof v==='number'&&Number.isFinite(v)))throw Error('Invalid dataset target_pos');
 return {taskId:String(row.mission_id),region:'Scene'+row.scene_id,description:row.target_text,pointENU:[p[1],p[0],-p[2]],coordinateSystem:'ENU_METERS',source:'CityAVOS/data/target_information_605.json: target_pos (NED to ENU)',label:'数据集目标标注',displayOnly:true,simulatorPresence:'unverified',meaning:'Dataset reference point, not a visual detection or proof of presence in the loaded simulator'};
}
export async function targetReference(base,id,region){
 const {project,row}=await task(base,id,region),folder=await realpath(resolve(project,'data/target_image')),path=await realpath(resolve(project,row.target_image_path)),rel=relative(folder,path),extension=extname(path).toLowerCase();
 if(rel.startsWith('..')||resolve(folder,rel)!==path||!['.png','.jpg','.jpeg','.webp'].includes(extension))throw Error('Invalid dataset reference image');
 return {bytes:await readFile(path),mime:extension==='.png'?'image/png':extension==='.webp'?'image/webp':'image/jpeg'};
}

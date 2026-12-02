// Native WebGL view: no XY projection of evidence, no third-party downloads.
// Unobserved model faces are a geometric prior, never sensor observations.
import {underlayerEvidence} from './coverage-display.mjs';
export function faceColor(kind,seen,blocked,lowerUnseen=false){
 return seen?[0,.65,blocked?-.43:.43]:lowerUnseen?[.15,.49,.9]:blocked?[.97,.73,.22]:kind===5?[.52,.59,.63]:[.83,.81,.76];
}
export function faceGeometry(world,index){
 const f=world.surfaceModel.faces,i=index*4,cell=f[i],kind=f[i+1],z=f[i+2],height=f[i+3],r=world.resolution;
 let x=world.bounds[0]+(cell%world.width+.5)*r,y=world.bounds[1]+(Math.floor(cell/world.width)+.5)*r;
 if(kind===1)x-=r/2;if(kind===2)x+=r/2;if(kind===3)y-=r/2;if(kind===4)y+=r/2;
 const a=(kind===1||kind===2)?[0,r/2,0]:[r/2,0,0],b=height?[0,0,height/2]:[0,r/2,0];
 return {cell,kind,z,area:height?r*height:r*r,center:[x,y,z],corners:[[-1,-1],[1,-1],[1,1],[-1,1]].map(([s,t])=>[x+s*a[0]+t*b[0],y+s*a[1]+t*b[1],z+s*a[2]+t*b[2]])};
}
export function decodeVoxel(world,s,key){
 const size=s.voxelWidth*s.voxelHeight,z=Math.floor(key/size),id=key-z*size,r=s.voxelResolution;
 return [world.bounds[0]+(id%s.voxelWidth+.5)*r,world.bounds[1]+(Math.floor(id/s.voxelWidth)+.5)*r,(z+.5)*s.verticalResolution];
}
export function columnDescription(world,state,cell){
 const seen=new Set(state.surfaceCoverage?.seenFaces||[]),blocked=new Set(state.surfaceCoverage?.occludedFaces||[]),f=world.surfaceModel?.faces||[],rows=[];
 for(let i=0;i<f.length;i+=4)if(f[i]===cell){const k=f[i+1],z=f[i+2],span=f[i+3];rows.push({z,span,kind:k,known:seen.has(i/4),blocked:blocked.has(i/4)});}
 const names=['顶面 / 地面','西立面','东立面','南立面','北立面','下层待验证'];
 const partial=state.states?.[cell]===6?'蓝色：上层已观测，下层尚未确认；下层只是几何假设，不计入已知面积，也不代表已识别为树下地面。':state.states?.[cell]===5?'该位置仅有部分表面观测，请查看三维绿色点；未确认整个面片的部分继续待扫。':'';
 return partial+(rows.length?rows.sort((a,b)=>b.z-a.z).map(r=>`${names[r.kind]} ${r.span?`${(r.z-r.span/2).toFixed(1)}–${(r.z+r.span/2).toFixed(1)}`:r.z.toFixed(1)} m：${r.known?'已知':r.blocked?'此视角被遮挡':'未观测'}${r.known&&r.blocked?'（此视角被遮挡）':''}`).join('；'):'该位置三维几何未知');
}
export class SurfaceView {
 constructor(canvas,targetLabel=null){
  this.targetLabel=targetLabel;this.target=null;this.centerOverride=null;
  this.canvas=canvas;this.gl=canvas.getContext('webgl',{antialias:true,alpha:false});this.yaw=-.55;this.elevation=.65;this.zoom=1;
  if(!this.gl)return;
  const gl=this.gl,shader=(type,source)=>{const s=gl.createShader(type);gl.shaderSource(s,source);gl.compileShader(s);if(!gl.getShaderParameter(s,gl.COMPILE_STATUS))throw Error(gl.getShaderInfoLog(s));return s;};
  this.program=gl.createProgram();
  gl.attachShader(this.program,shader(gl.VERTEX_SHADER,`attribute vec3 position;attribute vec3 color;uniform vec3 center;uniform vec4 turn;uniform vec3 scale;uniform float pointSize;varying vec3 tint;varying float height;void main(){vec3 p=position-center;float x=turn.x*p.x-turn.y*p.y;float d=turn.y*p.x+turn.x*p.y;float y=d*turn.z+p.z*turn.w;float depth=d*turn.w-p.z*turn.z;gl_Position=vec4(x*scale.x,y*scale.y,depth*scale.z,1.0);gl_PointSize=pointSize;tint=color;height=position.z;}`));
  gl.attachShader(this.program,shader(gl.FRAGMENT_SHADER,`precision mediump float;varying vec3 tint;varying float height;uniform vec2 limits;uniform vec2 displayMasks;void main(){if(height<limits.x||height>limits.y)discard;bool occluded=tint.b<0.0;vec3 c=vec3(tint.r,tint.g,abs(tint.b));if(displayMasks.x<0.5&&c.g>c.r+0.2&&c.g>c.b+0.1)c=vec3(0.83,0.81,0.76);if(displayMasks.y<0.5&&c.r>0.65&&c.g>0.4&&c.b<0.35)c=vec3(0.83,0.81,0.76);if(occluded&&displayMasks.y>0.5&&mod(gl_FragCoord.x+gl_FragCoord.y,9.0)<2.5)c=vec3(0.97,0.73,0.22);gl_FragColor=vec4(c,1.0);}`));
  gl.linkProgram(this.program);if(!gl.getProgramParameter(this.program,gl.LINK_STATUS))throw Error(gl.getProgramInfoLog(this.program));
  this.buffers=[];this.locations={};for(const name of ['center','turn','scale','pointSize','limits','displayMasks'])this.locations[name]=gl.getUniformLocation(this.program,name);
  let drag=null;canvas.onpointerdown=e=>{drag=[e.clientX,e.clientY,this.yaw,this.elevation];canvas.setPointerCapture(e.pointerId);};
  canvas.onpointermove=e=>{if(!drag)return;this.yaw=drag[2]+(e.clientX-drag[0])*.008;this.elevation=Math.max(.08,Math.min(1.5,drag[3]-(e.clientY-drag[1])*.008));this.draw();};
  canvas.onpointerup=()=>drag=null;canvas.onpointercancel=()=>drag=null;
  canvas.addEventListener('wheel',e=>{e.preventDefault();this.zoom=Math.max(.4,Math.min(12,this.zoom*Math.exp(-e.deltaY*.001)));this.draw();},{passive:false});
 }
 buffer(positions,colors,mode){
  const gl=this.gl;const item={mode,count:positions.length/3};
  for(const [name,values] of [['position',positions],['color',colors]]){item[name]=gl.createBuffer();gl.bindBuffer(gl.ARRAY_BUFFER,item[name]);gl.bufferData(gl.ARRAY_BUFFER,values instanceof Float32Array?values:new Float32Array(values),gl.STATIC_DRAW);}
  this.buffers.push(item);
 }
 update(world,state){
  if(!this.gl||state.surfaceCoverage?.version!==2||!world.surfaceModel)return;
  const signature=`${state.id}:${state.metrics.observedFrames}:${state.metrics.elapsed}`;if(signature===this.signature)return;this.signature=signature;
  const fresh=this.world!==world;this.world=world;this.state=state;
  const gl=this.gl;for(const b of this.buffers){gl.deleteBuffer(b.position);gl.deleteBuffer(b.color);}this.buffers=[];
  const s=state.surfaceCoverage,seen=new Set(s.seenFaces),blocked=new Set(s.occludedFaces),lower=new Set(s.lowerUnseenFaces??underlayerEvidence(world,s.seenFaces).lowerUnseenFaces),pos=new Float32Array(world.surfaceModel.count*18),colors=new Float32Array(pos.length);let cursor=0;
  const origin=[(world.bounds[0]+world.bounds[2])/2,(world.bounds[1]+world.bounds[3])/2,0];this.origin=origin;
  let low=Infinity,high=-Infinity;
  const add=(p,c)=>{pos[cursor]=p[0]-origin[0];pos[cursor+1]=p[1]-origin[1];pos[cursor+2]=p[2];colors.set(c,cursor);cursor+=3;};
  for(let i=0;i<world.surfaceModel.count;i++){
   const f=faceGeometry(world,i);low=Math.min(low,f.corners[0][2]);high=Math.max(high,f.corners[2][2]);
   // Negative blue carries an occlusion flag for yellow hatching over known
   // green faces. Historical knowledge and current visibility stay independent.
   const color=faceColor(f.kind,seen.has(i),blocked.has(i),lower.has(i));
   const shade=f.kind===1||f.kind===3?.83:1;
   for(const index of [0,1,2,0,2,3])add(f.corners[index],color.map(v=>v*shade));
  }
  this.buffer(pos,colors,gl.TRIANGLES);
  const vp=[],vc=[];for(const key of s.voxelKeys||[]){const p=decodeVoxel(world,s,key);low=Math.min(low,p[2]);high=Math.max(high,p[2]);vp.push(p[0]-origin[0],p[1]-origin[1],p[2]);vc.push(0,.72,.48);}
  this.buffer(vp,vc,gl.POINTS);
  const path=[],pc=[];for(const p of state.trail||[]){low=Math.min(low,p[2]);high=Math.max(high,p[2]);path.push(p[0]-origin[0],p[1]-origin[1],p[2]);pc.push(.29,.14,.45);}this.buffer(path,pc,gl.LINE_STRIP);
  if(state.pose){const p=state.pose;low=Math.min(low,p.z);high=Math.max(high,p.z);this.buffer([p.x-origin[0],p.y-origin[1],p.z],[.95,.22,.12],gl.POINTS);}
  this.range=[Number.isFinite(low)?Math.floor(low)-1:0,Number.isFinite(high)?Math.ceil(high)+1:60];
  if(fresh){this.zoom=1;this.customLimits=false;this.centerOverride=null;}
  if(!this.customLimits)this.limits=[...this.range];
  this.draw();
 }
 draw(){
  const gl=this.gl;if(!gl||!this.world)return;const c=this.canvas,dpr=Math.min(devicePixelRatio||1,2),w=c.clientWidth,h=c.clientHeight;if(!w||!h)return;
  if(c.width!==Math.round(w*dpr)||c.height!==Math.round(h*dpr)){c.width=Math.round(w*dpr);c.height=Math.round(h*dpr);}
  gl.viewport(0,0,c.width,c.height);gl.clearColor(.95,.97,.96,1);gl.clear(gl.COLOR_BUFFER_BIT|gl.DEPTH_BUFFER_BIT);gl.enable(gl.DEPTH_TEST);gl.depthFunc(gl.LEQUAL);gl.useProgram(this.program);
  const b=this.world.bounds,span=Math.max(b[2]-b[0],b[3]-b[1],this.range[1]-this.range[0])*1.45,scale=2*this.zoom/span;
  const center=this.centerOverride||[0,0,(this.range[0]+this.range[1])*.3];gl.uniform3fv(this.locations.center,center);
  gl.uniform4f(this.locations.turn,Math.cos(this.yaw),Math.sin(this.yaw),Math.sin(this.elevation),Math.cos(this.elevation));
  gl.uniform3f(this.locations.scale,scale*h/w,scale,1/(span*4));gl.uniform2fv(this.locations.limits,this.limits||this.range);
  gl.uniform2f(this.locations.displayMasks,this.options?.scanned===false?0:1,this.options?.blocked===false?0:1);
  this.buffers.forEach((b,i)=>{if(i===1&&this.options?.scanned===false||i===2&&this.options?.trail===false)return;for(const name of ['position','color']){const a=gl.getAttribLocation(this.program,name);gl.bindBuffer(gl.ARRAY_BUFFER,b[name]);gl.enableVertexAttribArray(a);gl.vertexAttribPointer(a,3,gl.FLOAT,false,0,0);}
   gl.uniform1f(this.locations.pointSize,i===3?10*dpr:Math.max(1.2,scale*h*.5*.55)*dpr);gl.drawArrays(b.mode,0,b.count);
  });
  this.drawTarget(center,scale,w,h,dpr);
 }
 focusTarget(target){
  if(!this.origin)return;this.centerOverride=[target.pointENU[0]-this.origin[0],target.pointENU[1]-this.origin[1],target.pointENU[2]];
  this.zoom=2;this.draw();
 }
 drawTarget(center,scale,w,h,dpr){
  if(this.targetLabel)this.targetLabel.hidden=true;
  if(!this.target||!this.origin)return;
  const gl=this.gl,p=this.target.pointENU,x=p[0]-this.origin[0],y=p[1]-this.origin[1],z=p[2];
  // Diagnostic annotations remain visible through geometry and height filters;
  // they are rendered separately and never counted as observed surfaces.
  if(!this.targetBuffer)this.targetBuffer=gl.createBuffer();gl.bindBuffer(gl.ARRAY_BUFFER,this.targetBuffer);
  gl.bufferData(gl.ARRAY_BUFFER,new Float32Array([x-1.5,y,z,x+1.5,y,z,x,y-1.5,z,x,y+1.5,z,x,y,z,x,y,z+4]),gl.DYNAMIC_DRAW);
  const pos=gl.getAttribLocation(this.program,'position'),color=gl.getAttribLocation(this.program,'color');gl.enableVertexAttribArray(pos);gl.vertexAttribPointer(pos,3,gl.FLOAT,false,0,0);gl.disableVertexAttribArray(color);gl.vertexAttrib3f(color,.72,.1,.76);
  gl.disable(gl.DEPTH_TEST);gl.uniform2f(this.locations.limits,-1e6,1e6);gl.drawArrays(gl.LINES,0,6);gl.uniform1f(this.locations.pointSize,10*dpr);gl.drawArrays(gl.POINTS,5,1);gl.enable(gl.DEPTH_TEST);
  if(this.targetLabel){const dx=x-center[0],dy=y-center[1],dz=z+4-center[2],a=Math.cos(this.yaw)*dx-Math.sin(this.yaw)*dy,b=Math.sin(this.yaw)*dx+Math.cos(this.yaw)*dy;
   const sx=w/2+a*scale*h/2,sy=h/2-(b*Math.sin(this.elevation)+dz*Math.cos(this.elevation))*scale*h/2;
   this.targetLabel.hidden=sx<0||sx>w||sy<0||sy>h;this.targetLabel.style.left=(sx+9)+'px';this.targetLabel.style.top=(sy-12)+'px';this.targetLabel.textContent=`数据集目标 #${this.target.taskId}`;
  }
 }
}

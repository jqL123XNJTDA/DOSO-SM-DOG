/* Self-contained orthographic URDF reference viewer. Only local mesh assets are fetched. */
'use strict';
(()=> {
const $=id=>document.getElementById(id),canvas=$('model'),over=$('overlay'),stage=$('stage'),ctx=over.getContext('2d');
const legs={FR:['右前','CAN6',1],FL:['左前','CAN6',4],RR:['右后','CAN2',1],RL:['左后','CAN3',1]};
const deg=Math.PI/180, dot=(a,b)=>a[0]*b[0]+a[1]*b[1]+a[2]*b[2],
 add=(a,b)=>a.map((x,i)=>x+b[i]),sub=(a,b)=>a.map((x,i)=>x-b[i]),scale=(a,k)=>a.map(x=>x*k),
 cross=(a,b)=>[a[1]*b[2]-a[2]*b[1],a[2]*b[0]-a[0]*b[2],a[0]*b[1]-a[1]*b[0]],unit=a=>scale(a,1/(Math.hypot(...a)||1));
const I=()=>[1,0,0,0,0,1,0,0,0,0,1,0,0,0,0,1];
function mul(a,b){const c=new Array(16);for(let j=0;j<4;j++)for(let i=0;i<4;i++)c[4*j+i]=a[i]*b[4*j]+a[i+4]*b[4*j+1]+a[i+8]*b[4*j+2]+a[i+12]*b[4*j+3];return c}
function move(p){const m=I();m[12]=p[0];m[13]=p[1];m[14]=p[2];return m}
function rotate(axis,ang){const [x,y,z]=unit(axis),s=Math.sin(ang),c=Math.cos(ang),t=1-c;return [
 c+x*x*t,y*x*t+z*s,z*x*t-y*s,0,x*y*t-z*s,c+y*y*t,z*y*t+x*s,0,x*z*t+y*s,y*z*t-x*s,c+z*z*t,0,0,0,0,1]}
function origin(v){const [r,p,y]=v.rpy;return mul(move(v.xyz),mul(rotate([0,0,1],y),mul(rotate([0,1,0],p),rotate([1,0,0],r))))}
const pt=(m,p)=>[0,1,2].map(i=>m[i]*p[0]+m[4+i]*p[1]+m[8+i]*p[2]+m[12+i]);
let gl,program,loc={},objects=[],meshData={},grid,feet={},jointPos={},data,anchors=[],ready=false,ra=0;
let current='FR',view='orbit',yaw=-56*deg,pitch=21*deg,zoom=1,cam,W,H,vp,DPR=1;
const sides=leg=>leg[1]==='R'?-1:1;
const modes={orbit:'整机斜视',side:'选中腿侧视',front:'机头正视',free:'自由视角'};
function updatePanel(){
 const [name,bus,start]=legs[current],right=sides(current)<0,front=current[0]==='F';
 $('legTitle').textContent=name+'目标关节角';$('bus').textContent=bus;$('knee').textContent=(right?'+':'−')+'38.89°';
 [0,1,2].forEach(i=>$('id'+i).textContent='ID '+(start+i));
 $('dirTitle').textContent=name+'正方向';$('dir').textContent='从图示姿态小幅移动，髋角增加时足端向'+(front?'右':'左')+'，大腿角增加时膝部向'+(right?'上':'下')+'，小腿角增加时足端向'+(right?'后下':'前上')+'。';
 for(const b of document.querySelectorAll('[data-leg]'))b.setAttribute('aria-pressed',String(b.dataset.leg===current));
 for(const b of document.querySelectorAll('[data-view]'))b.setAttribute('aria-pressed',String(b.dataset.view===view));
 $('viewBadge').textContent=modes[view]+' · '+current;
}
function cameraMode(mode){
 view=mode;
 if(mode==='side'){yaw=sides(current)*Math.PI/2;pitch=0}
 if(mode==='front'){yaw=0;pitch=0}
 if(mode==='orbit'){yaw=sides(current)*(current[0]==='F'?56:122)*deg;pitch=21*deg}
 updatePanel();req();
}
function req(){if(ready&&!ra)ra=requestAnimationFrame(()=>{ra=0;render()})}
function fallback(msg){
 ready=false;stage.dataset.ready='false';stage.classList.add('static');$('fallback').hidden=false;$('renderState').textContent=msg+' · 静态参考';
 document.querySelectorAll('[data-view],.zoom button').forEach(b=>b.disabled=true);
}
function prog(){
 const vs='attribute vec3 pos,norm;uniform mat4 vp,model; varying vec3 N;void main(){N=mat3(model)*norm;gl_Position=vp*model*vec4(pos,1.);}';
 const fs='precision mediump float; varying vec3 N;uniform vec3 base,eye;uniform float isGrid;void main(){if(isGrid>0.5){gl_FragColor=vec4(base,1.);return;}vec3 n=normalize(N);if(dot(n,eye)<0.)n=-n;vec3 light=normalize(vec3(.35,-.37,.87));float diffuse=max(dot(n,light),0.);float ambient=.71+.13*n.z;float spec=pow(max(dot(n,normalize(light+eye)),0.),34.)*.16;gl_FragColor=vec4(clamp(base*(ambient+.34*diffuse)+vec3(spec),0.,1.),1.);}';
 const p=gl.createProgram();for(const [type,src] of [[gl.VERTEX_SHADER,vs],[gl.FRAGMENT_SHADER,fs]]){const s=gl.createShader(type);gl.shaderSource(s,src);gl.compileShader(s);if(!gl.getShaderParameter(s,gl.COMPILE_STATUS))throw Error(gl.getShaderInfoLog(s));gl.attachShader(p,s)}
 gl.linkProgram(p);if(!gl.getProgramParameter(p,gl.LINK_STATUS))throw Error(gl.getProgramInfoLog(p));return p;
}
function buf(type,arr){const b=gl.createBuffer();gl.bindBuffer(type,b);gl.bufferData(type,arr,gl.STATIC_DRAW);return b}
function geom(p,ind){
 const n=new Float32Array(p.length);
 for(let k=0;k<ind.length;k+=3){
  const a=ind[k]*3,b=ind[k+1]*3,c=ind[k+2]*3,ux=p[b]-p[a],uy=p[b+1]-p[a+1],uz=p[b+2]-p[a+2],vx=p[c]-p[a],vy=p[c+1]-p[a+1],vz=p[c+2]-p[a+2];
  const nx=uy*vz-uz*vy,ny=uz*vx-ux*vz,nz=ux*vy-uy*vx;
  for(const i of [a,b,c]){n[i]+=nx;n[i+1]+=ny;n[i+2]+=nz}
 }
 const lo=[Infinity,Infinity,Infinity],hi=[-Infinity,-Infinity,-Infinity];
 for(let i=0;i<p.length;i+=3){const len=Math.hypot(n[i],n[i+1],n[i+2])||1;
  for(let j=0;j<3;j++){n[i+j]/=len;lo[j]=Math.min(lo[j],p[i+j]);hi[j]=Math.max(hi[j],p[i+j])}}
 return {p:buf(gl.ARRAY_BUFFER,p),n:buf(gl.ARRAY_BUFFER,n),i:buf(gl.ELEMENT_ARRAY_BUFFER,ind),count:ind.length,lo,hi};
}
function initModel(meta,bytes){
 const transforms={[meta.root]:I()},angles={},joints=Object.fromEntries(meta.joints.map(j=>[j.name,j]));
 // Calculate the calibration angle from the actual foot sphere's centre in the
 // zero-pose calf frame. Both legs have signed revolute axes in the URDF.
 for(const leg of Object.keys(legs)){
  const name=leg.toLowerCase(),k=joints[name+'_calf_joint'],a=joints[name+'_foot_joint'];
  if(!k||!a||a.parent!==k.child||meta.feet[leg].link!==a.child||Math.abs(k.axis[1])<.999)throw Error('关节结构不匹配');
  const f=pt(origin(a),meta.feet[leg].xyz);
  angles[k.name]=(60*deg-Math.atan2(-f[2],f[0]))/k.axis[1];
  if(angles[k.name]<k.lower||angles[k.name]>k.upper)throw Error('参考角超出关节限位');
 }
 while(meta.joints.some(j=>!transforms[j.child])){
  let changed=false;for(const j of meta.joints){if(transforms[j.child]||!transforms[j.parent])continue;
   const m=mul(transforms[j.parent],origin(j));jointPos[j.name]=pt(m,[0,0,0]);transforms[j.child]=angles[j.name]?mul(m,rotate(j.axis,angles[j.name])):m;changed=true}
  if(!changed)throw Error('无效的关节树');
 }
 for(const [leg,f] of Object.entries(meta.feet))feet[leg]=pt(transforms[f.link],f.xyz);
 for(const [key,m] of Object.entries(meta.meshes))meshData[key]=geom(new Float32Array(bytes,m.posOffset,m.vertexCount*3),new Uint16Array(bytes,m.indexOffset,m.indexCount));
 for(const l of meta.links)for(const v of l.visuals){
  const m=mul(transforms[l.name],origin(v)),g=meshData[v.mesh];if(!g)throw Error('缺少网格');
  objects.push({m,g,col:v.color.slice(0,3),leg:/^(fr|fl|rr|rl)_/i.exec(l.name)?.[1].toUpperCase()});
  for(const x of [g.lo[0],g.hi[0]])for(const y of [g.lo[1],g.hi[1]])for(const z of [g.lo[2],g.hi[2]])anchors.push(pt(m,[x,y,z]));
 }
 const planeZ=Math.min(...Object.values(feet).map((p,i)=>p[2]-Object.values(meta.feet)[i].radius))-.036;
 const gridv=[];for(let i=-10;i<=10;i++){const t=i*.05;gridv.push(-.6,t,planeZ,.6,t,planeZ,t,-.48,planeZ,t,.48,planeZ)}
 grid={p:buf(gl.ARRAY_BUFFER,new Float32Array(gridv)),count:gridv.length/3};
}
function setAttr(loc,b){gl.bindBuffer(gl.ARRAY_BUFFER,b);gl.vertexAttribPointer(loc,3,gl.FLOAT,false,0,0);gl.enableVertexAttribArray(loc)}
function frame(){
 const cos=Math.cos(pitch),back=[Math.cos(yaw)*cos,Math.sin(yaw)*cos,Math.sin(pitch)],right=[-Math.sin(yaw),Math.cos(yaw),0],up=cross(back,right);
 let xl=Infinity,xh=-Infinity,yl=Infinity,yh=-Infinity;
 for(const p of anchors){const x=dot(p,right),y=dot(p,up);xl=Math.min(xl,x);xh=Math.max(xh,x);yl=Math.min(yl,y);yh=Math.max(yh,y)}
 const cx=(xl+xh)/2,cy=(yl+yh)/2,usableW=Math.max(.45,W>510?.83:.84),usableH=.77;
 const px=zoom*Math.min(W*usableW/(xh-xl),H*usableH/(yh-yl));
 const a=px*2/W,b=px*2/H;
 cam={right,up,back,project:p=>[W/2+px*(dot(p,right)-cx),H/2-px*(dot(p,up)-cy)],px};
 vp=new Float32Array([a*right[0],b*up[0],-back[0],0,a*right[1],b*up[1],-back[1],0,a*right[2],b*up[2],-back[2],0,-a*cx,-b*cy,0,1]);
}
function drawGrid(){gl.uniformMatrix4fv(loc.model,false,I());gl.uniform1f(loc.isGrid,1);gl.uniform3f(loc.base,.832,.868,.84);
 setAttr(loc.pos,grid.p);gl.disableVertexAttribArray(loc.norm);gl.vertexAttrib3f(loc.norm,0,0,1);gl.drawArrays(gl.LINES,0,grid.count);gl.uniform1f(loc.isGrid,0)}
function render(){
 const r=stage.getBoundingClientRect();W=r.width;H=r.height;if(!W||!H)return;DPR=Math.min(window.devicePixelRatio||1,2);
 const ww=Math.round(W*DPR),hh=Math.round(H*DPR);
 if(canvas.width!==ww||canvas.height!==hh||over.width!==ww||over.height!==hh){canvas.width=over.width=ww;canvas.height=over.height=hh}
 frame();gl.viewport(0,0,ww,hh);gl.clearColor(0,0,0,0);gl.clear(gl.COLOR_BUFFER_BIT|gl.DEPTH_BUFFER_BIT);gl.enable(gl.DEPTH_TEST);gl.useProgram(program);
 gl.uniformMatrix4fv(loc.vp,false,vp);gl.uniform3fv(loc.eye,cam.back);drawGrid();
 for(const o of objects){
  const c=o.col.map((x,i)=>o.leg===current?x*.55+[.74,.48,.22][i]*.45:o.leg?x*.81+.11:x);
  gl.uniformMatrix4fv(loc.model,false,o.m);gl.uniform3fv(loc.base,c);
  setAttr(loc.pos,o.g.p);setAttr(loc.norm,o.g.n);gl.bindBuffer(gl.ELEMENT_ARRAY_BUFFER,o.g.i);gl.drawElements(gl.TRIANGLES,o.g.count,gl.UNSIGNED_SHORT,0);
 }
 drawOverlay();
}
function drawOverlay(){
 ctx.setTransform(DPR,0,0,DPR,0,0);ctx.clearRect(0,0,W,H);ctx.lineJoin='round';ctx.lineCap='round';ctx.font='600 11px system-ui, sans-serif';
 const P=cam.project,K=jointPos[current.toLowerCase()+'_calf_joint'],T=jointPos[current.toLowerCase()+'_thigh_joint'],F=feet[current];
 const line=(points,col,w=2,dash=[])=>{ctx.strokeStyle=col;ctx.lineWidth=w;ctx.setLineDash(dash);ctx.beginPath();points.forEach(([x,y],i)=>{if(i)ctx.lineTo(x,y);else ctx.moveTo(x,y)});ctx.stroke();ctx.setLineDash([])};
 function label(txt,x,y,color){const tw=ctx.measureText(txt).width;x=Math.max(4,Math.min(W-11-tw,x));y=Math.max(19,Math.min(H-5,y));
  ctx.fillStyle='rgba(252,254,249,.94)';ctx.fillRect(x-2,y-13,tw+8,18);ctx.fillStyle=color;ctx.fillText(txt,x+2,y)}
 const mark=(p,col)=>{const [x,y]=P(p);ctx.beginPath();ctx.arc(x,y,4.4,0,2*Math.PI);ctx.fillStyle='#fffaf0';ctx.fill();ctx.strokeStyle=col;ctx.lineWidth=2.3;ctx.stroke()};
 // A forward arrow above the midpoint of the front hips keeps left/right side
 // views unambiguous even though the headless robot has no physical head.
 const fore=add(scale(add(jointPos.fr_hip_joint,jointPos.fl_hip_joint),.5),[0,0,.086]);
 const a=P(fore),end=P(add(fore,[.106,0,0])),dx=end[0]-a[0],dy=end[1]-a[1],len=Math.hypot(dx,dy);
 if(len>12){const ux=dx/len,uy=dy/len;
  line([a,end,[end[0]-ux*8-uy*3,end[1]-uy*8+ux*3]],'#386b63',1.8);
  line([end,[end[0]-ux*8+uy*3,end[1]-uy*8-ux*3]],'#386b63',1.8);
  label('机头 +X',end[0]-21,end[1]-7,'#28534e')}
 const amber='#995515',teal='#325f59',ref=add(K,[.105,0,0]);
 line([P(K),P(ref)],'#fff',4);line([P(K),P(ref)],teal,1.4,[4,4]);
 line([P(T),P(K),P(F)],'#fff6df',4.5);line([P(T),P(K),P(F)],amber,2.1);
 const arc=Array.from({length:20},(_,i)=>P(add(K,[.065*Math.cos(60*deg*i/19),0,-.065*Math.sin(60*deg*i/19)])));
 line(arc,amber,1.4);
 const s=cam.right[0]>=0?1:-1,side=view==='side';
 for(const p of [K,T,F])mark(p,amber);
 let [kx,ky]=P(K),[tx,ty]=P(T),[fx,fy]=P(F);
 label('膝轴',kx+(s===1?-37:8),ky-9,amber);label('大腿转轴',tx+(s===1?5:-55),ty-10,amber);label(current+' 脚垫球心',fx-24,fy+19,amber);
 if(side){const t=P(add(K,[.076*Math.cos(28*deg),0,-.076*Math.sin(28*deg)]));label('60°',t[0]-9,t[1]+6,amber)}
 if(view==='orbit'||view==='free'){for(const [leg,p] of Object.entries(feet)){if(leg===current)continue;const [x,y]=P(p);label(leg,x-9,y+15,'#536966')}}
 // Small model-coordinate compass. The side view can be viewed from either leg.
 const x=43,y=H-32;ctx.font='600 10px system-ui, sans-serif';
 for(const [v,name,col] of [[[1,0,0],'前','#276759'],[[0,1,0],'左','#536b8b'],[[0,0,1],'上','#935f39']]){
  const dx=dot(v,cam.right),dy=-dot(v,cam.up);if(Math.hypot(dx,dy)<.16)continue;
  line([[x,y],[x+21*dx,y+21*dy]],col,2);ctx.fillStyle=col;ctx.fillText(name,x+27*dx-4,y+27*dy+3);
 }
}
function zoomTo(z){zoom=Math.max(.58,Math.min(2.4,z));req()}
const touches=new Map();let pinch=null;
const touchSpan=()=>{const [a,b]=[...touches.values()];return b?Math.hypot(a[0]-b[0],a[1]-b[1]):null};
canvas.addEventListener('pointerdown',ev=>{if(!ready)return;touches.set(ev.pointerId,[ev.clientX,ev.clientY]);canvas.setPointerCapture(ev.pointerId);pinch=touchSpan()});
canvas.addEventListener('pointermove',ev=>{const old=touches.get(ev.pointerId);if(!old)return;touches.set(ev.pointerId,[ev.clientX,ev.clientY]);
 if(touches.size>1){const d=touchSpan();if(pinch>3&&d>3)zoomTo(zoom*d/pinch);pinch=d;return}
 yaw-=(ev.clientX-old[0])*.008;pitch=Math.max(-1.28,Math.min(1.38,pitch+(ev.clientY-old[1])*.007));view='free';updatePanel();req()});
for(const e of ['pointerup','pointercancel','lostpointercapture'])canvas.addEventListener(e,ev=>{touches.delete(ev.pointerId);pinch=touchSpan()});
canvas.addEventListener('wheel',e=>{if(!ready)return;e.preventDefault();zoomTo(zoom*Math.exp(-Math.sign(e.deltaY)*.10))},{passive:false});
canvas.addEventListener('keydown',e=>{if(!ready)return;const d=10*deg;if(e.key==='ArrowLeft')yaw-=d;else if(e.key==='ArrowRight')yaw+=d;else if(e.key==='ArrowUp')pitch=Math.min(1.38,pitch+d);else if(e.key==='ArrowDown')pitch=Math.max(-1.28,pitch-d);else return;e.preventDefault();view='free';updatePanel();req()});
for(const b of document.querySelectorAll('[data-leg]'))b.addEventListener('click',()=>{current=b.dataset.leg;if(view==='side'||view==='orbit')cameraMode(view);else {updatePanel();req()}});
for(const b of document.querySelectorAll('[data-view]'))b.addEventListener('click',()=>cameraMode(b.dataset.view));
$('in').onclick=()=>zoomTo(zoom*1.18);$('out').onclick=()=>zoomTo(zoom/1.18);$('reset').onclick=()=>{zoom=1;current='FR';cameraMode('orbit')};
canvas.addEventListener('webglcontextlost',e=>{e.preventDefault();fallback('三维显示已中断')});
canvas.addEventListener('webglcontextrestored',()=>location.reload());
async function start(){
 updatePanel();
 try{
  gl=canvas.getContext('webgl',{alpha:true,antialias:true,depth:true,powerPreference:'low-power'});
  if(!gl||!ctx){fallback('浏览器未提供 WebGL');return}
  const urls=['./model.json','./model.bin'];const rr=await Promise.all(urls.map(x=>fetch(x)));if(rr.some(r=>!r.ok))throw Error('机械网格读取失败');
  data=await rr[0].json();const bytes=await rr[1].arrayBuffer();
  program=prog();for(const n of ['vp','model','eye','base','isGrid'])loc[n]=gl.getUniformLocation(program,n);for(const n of ['pos','norm'])loc[n]=gl.getAttribLocation(program,n);
  initModel(data,bytes);ready=true;stage.dataset.ready='true';stage.classList.remove('static');$('fallback').hidden=true;$('renderState').textContent='已加载 V67 机械网格';
  if(typeof ResizeObserver!=='undefined')new ResizeObserver(req).observe(stage);window.addEventListener('resize',req);render();
 }catch(e){console.error(e);fallback('机械网格未能显示')}
}
start();
})();

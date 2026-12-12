/* V67 read-only observer. Geometry and joint origins come from the local URDF assets. */
'use strict';
(()=>{
const M=window.LivePoseMath,$=s=>document.getElementById(s),stage=$('stage'),canvas=$('liveCanvas'),over=$('guideCanvas'),ctx=over.getContext('2d');
// A same-origin operator page can feed the already-calibrated signals to this read-only renderer.
// This embedding mode opens no telemetry connection, never sends commands and never accepts targets.
const operatorEmbed=window.parent!==window && new URLSearchParams(location.search).get('control')==='1';
let operatorPacket=null;
if(operatorEmbed)document.documentElement.classList.add('operator-embed');
const legs={FR:'右前',FL:'左前',RR:'右后',RL:'左后'},axes={hip:'髋',thigh:'大腿',calf:'小腿'};
const put=(id,value)=>{const el=$(id);if(el.textContent!==value)el.textContent=value};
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

let gl,program,loc={},meshes={};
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
function setAttr(loc,b){gl.bindBuffer(gl.ARRAY_BUFFER,b);gl.vertexAttribPointer(loc,3,gl.FLOAT,false,0,0);gl.enableVertexAttribArray(loc)}
let meta,ordered=[],limits=new Map(),visuals=[],refs=new Map(),rows=new Map(),imu=null,imu0=null;
let estimates=new Map(),rootRotation=I(),yaw=-.98,pitch=.38,zoom=1,view='orbit',paintId=0,signature='';
let demo=false,imuDirect=true,gen=0,calProblem='',renderer='loading';const previous=new Map();
const jp=(m)=>[m[12],m[13],m[14]], radText=v=>Number.isFinite(v)?(v/deg).toFixed(2)+'°':'—';
const fallbackQ=j=>j.name.includes('_calf_')?(j.lower+j.upper)/2:0;
const measured=new Map(),FG=window.V67FoldGeometry;
let rigid=null,rigidError='',staticCad=false;
async function loadRigid(){
 try{
  const src=$('live-embedded-rigid-fold'),s=src?JSON.parse(src.textContent):await jsonFile('./rigid_fold.json');
  if(s?.schema!=='v67-rigid-fold/v1'||!meta||s.urdf_sha256!==meta.urdfSha256||!s.legs||Object.keys(s.legs).length!==4)throw Error();
  for(const l of Object.keys(legs)){
   const v=s.legs[l],geo=FG?.fromModel(meta,l),lim=limits.get(l.toLowerCase()+'_calf_joint');
   if(!v||!geo?.ok||!lim||!Number.isFinite(v.model_rad)||Math.abs(v.model_rad)>Math.PI||
      !Number.isFinite(v.opening_deg)||v.opening_deg<0||v.opening_deg>180||
      Math.abs(v.opening_deg-(geo.zeroDeg+geo.slope*v.model_rad/deg))>.1||
      !['thigh-calf','thigh-foot'].includes(v.contact_pair))throw Error();
  }
  rigid=s.legs;rigidError='';
 }catch(e){rigid=null;rigidError='CAD 角度文件不可用或与机械模型不一致。'}
 update();
}
let recordIdentity=null,storageKey=null,restoredKey=null,hasStored=false;
function savedAngles(text){
 const saved=JSON.parse(text);if(saved?.schema!==1||saved.binding!==recordIdentity.binding||!saved.angles||typeof saved.angles!=='object'||Array.isArray(saved.angles))throw Error();
 const entries=Object.entries(saved.angles);
 if(!entries.length||entries.some(([l,v])=>!Object.hasOwn(legs,l)||!Number.isFinite(v)||!FG.fromOpening(meta,l,v).ok))throw Error();
 return entries;
}
function armFoldStorage(){
 if(!meta||!recordIdentity||!FG||!/^[a-f0-9]{64}$/.test(meta.urdfSha256))return;
 storageKey='v67.fold-opening.v1.'+meta.urdfSha256+'.'+recordIdentity.id;
 if(restoredKey===storageKey)return;restoredKey=storageKey;
 try{const text=localStorage.getItem(storageKey);if(!text)return;hasStored=true;
  const entries=savedAngles(text);
  for(const [l,v] of entries){const f=$('opening-'+l);f.value=String(v);applyOpening(l,false)}
  put('foldStorageMsg','已恢复 '+entries.length+' 条腿的实测角。启用方向假设预览即可查看。');
 }catch(e){put('foldStorageMsg','本浏览器的记录无法读取或与当前参考不符，本页可重新输入。')}
}
function opening(l){
 const f=$('opening-'+l);if(!f||!f.value||!meta||!FG)return null;
 return FG.fromOpening(meta,l,f.valueAsNumber);
}
function applyOpening(l,activate=true){
 const field=$('opening-'+l),sol=opening(l);
 if(!sol?.ok||refs.size!==12)return false;
 measured.set(l,{alpha:field.valueAsNumber,rad:sol.modelRad});$('knee-'+l).value='';
 if(activate){demo=false;staticCad=false;$('preview').checked=true;put('foldStorageMsg',legs[l]+'实测角已用于本页。需要下次继续使用时，请点保存。');update()}
 return true;
}
function resetFold(l){
 measured.delete(l);$('opening-'+l).value='';$('knee-'+l).value='';
}
function paintFold(l){
 const field=$('opening-'+l),sol=opening(l),hit=measured.get(l),pending=field.validity.badInput||!!field.value;
 $('applyOpening-'+l).disabled=!sol?.ok||refs.size!==12||!!hit;
 let msg='等本腿实测角';const range=FG&&meta?FG.fromModel(meta,l):null;
 if(hit)msg='已应用 · 模型收拢膝角 '+radText(hit.rad);
 else if($('knee-'+l).value)msg='使用临时手填模型角 · 未保存';
 else if(sol?.ok)msg='可换算为 '+radText(sol.modelRad)+'，请点应用';
 else if(sol?.reason==='out_of_range'&&Number.isFinite(sol.extrapolatedDeg)&&range?.ok){
  msg='实测 α '+field.valueAsNumber+'°，按同一屈曲方向换算 q 约 '+sol.extrapolatedDeg.toFixed(2)+'°。超出模型仿真窗口（夹角约 '+range.minDeg.toFixed(2)+'°～'+range.maxDeg.toFixed(2)+'°）。请核对三点、实物与模型，可提交正侧照片。保留本页输入，不应用，也不截到限位。';
 }else if(pending)msg=range?.ok?'不能应用。请输入 0°～180° 内夹角，并核对三点。模型夹角约 '+range.minDeg.toFixed(2)+'°～'+range.maxDeg.toFixed(2)+'°':'模型或角度无效';
 $('openingResult-'+l).classList.toggle('outside',!!(pending&&sol?.reason==='out_of_range'));
 put('openingResult-'+l,msg);
 return !hit&&pending;
}
function queue(){if(!paintId&&!document.hidden)paintId=requestAnimationFrame(()=>{paintId=0;render()})}
function prepare(m){
 if(m?.root!=='base_link'||m.units!=='m'||m.formatVersion!==1||m.joints.length!==18||!Object.keys(legs).every(k=>m.feet?.[k]?.link))throw Error('机械模型结构不匹配');
 const seen=new Set([m.root]),joints=m.joints.slice(),result=[];
 while(joints.length){let i=joints.findIndex(j=>seen.has(j.parent));if(i<0)throw Error('模型关节树不连续');
  const j=joints.splice(i,1)[0];if(seen.has(j.child))throw Error('重复链接');seen.add(j.child);result.push({...j,mat:origin(j)})}
 if(!M.bindings.every(b=>result.some(j=>j.type==='revolute'&&j.name===b.name&&Number.isFinite(j.lower)&&Number.isFinite(j.upper))))throw Error('模型关节名不匹配');
 ordered=result;limits=new Map(result.map(j=>[j.name,j]));visuals=m.links.flatMap(l=>l.visuals.map(v=>({name:l.name,origin:origin(v),mesh:v.mesh,color:v.color.slice(0,3)})));meta=m;
}
function buildGL(bytes){
 const g=canvas.getContext('webgl',{alpha:true,antialias:true,depth:true,powerPreference:'low-power'});if(!g)throw Error('WebGL 不可用');gl=g;program=prog();
 for(const n of ['vp','model','eye','base','isGrid'])loc[n]=g.getUniformLocation(program,n);for(const n of ['pos','norm'])loc[n]=g.getAttribLocation(program,n);
 meshes={};for(const [k,m] of Object.entries(meta.meshes))meshes[k]=geom(new Float32Array(bytes,m.posOffset,m.vertexCount*3),new Uint16Array(bytes,m.indexOffset,m.indexCount));
 renderer='webgl';stage.dataset.renderer=renderer;put('renderStatus','V67 机械网格');queue();
}
function bones(){gl=null;renderer='skeleton';stage.dataset.renderer=renderer;put('renderStatus','V67 关节骨架');queue()}
function render(){
 if(!meta||!ctx)return;
 const {width:W,height:H}=stage.getBoundingClientRect();if(!W||!H)return;
 const dpr=Math.min(2,window.devicePixelRatio||1),w=Math.round(W*dpr),h=Math.round(H*dpr);
 if(canvas.width!==w||canvas.height!==h){canvas.width=over.width=w;canvas.height=over.height=h}
 const back=[Math.cos(pitch)*Math.cos(yaw),Math.cos(pitch)*Math.sin(yaw),Math.sin(pitch)],right=[-Math.sin(yaw),Math.cos(yaw),0],up=cross(back,right);
 const px=zoom*Math.min(W/.84,H/.62),center=[0,0,-.03],cx=dot(right,center),cy=dot(up,center),a=2*px/W,b=2*px/H;
 const project=p=>[W/2+px*(dot(right,p)-cx),H/2-px*(dot(up,p)-cy)];
 const vp=new Float32Array([a*right[0],b*up[0],-back[0],0,a*right[1],b*up[1],-back[1],0,a*right[2],b*up[2],-back[2],0,-a*cx,-b*cy,0,1]);
 const still=staticCad&&rigid,shapeBase=still?I():rootRotation;
 const tree=new Map([[meta.root,{m:shapeBase,valid:true,body:true,warning:false}]]),pivots=new Map();let driven=0;
 for(const j of ordered){const parent=tree.get(j.parent),pivot=mul(parent.m,j.mat),movable=j.type==='revolute',e=estimates.get(j.name);
  const q=still?(j.name.includes('_calf_')?rigid[j.name.slice(0,2).toUpperCase()].model_rad:0):e?.angleRad;
  pivots.set(j.name,jp(pivot));
  const valid=parent.valid&&(!movable||Number.isFinite(q)),m=movable?mul(pivot,rotate(j.axis,valid?q:fallbackQ(j))):pivot;
  const warning=valid&&(parent.warning || (movable && (still?(q<j.lower||q>j.upper):!!e?.outsideSim)));
  tree.set(j.child,{m,valid,body:parent.body&&!movable,warning});if(valid&&movable&&!still)driven++;
 }
 stage.dataset.drivenLinks=String(driven);stage.dataset.visibleLinks=String(tree.size);
 ctx.setTransform(dpr,0,0,dpr,0,0);ctx.clearRect(0,0,W,H);ctx.lineJoin='round';ctx.lineCap='round';ctx.font='600 12px system-ui,sans-serif';
 function line(pts,col,width=2,dash=[]){ctx.strokeStyle=col;ctx.lineWidth=width;ctx.setLineDash(dash);ctx.beginPath();pts.forEach(([x,y],i)=>i?ctx.lineTo(x,y):ctx.moveTo(x,y));ctx.stroke();ctx.setLineDash([])}
 function label(s,p,col){let [x,y]=p;const tw=ctx.measureText(s).width;x=Math.max(4,Math.min(W-tw-7,x-tw/2));y=Math.max(16,Math.min(H-6,y));ctx.fillStyle='rgba(248,251,247,.92)';ctx.fillRect(x-3,y-12,tw+6,15);ctx.fillStyle=col;ctx.fillText(s,x,y)}
 const body=m=>pt(shapeBase,m);
 if(gl){gl.viewport(0,0,w,h);gl.clearColor(0,0,0,0);gl.clear(gl.COLOR_BUFFER_BIT|gl.DEPTH_BUFFER_BIT);gl.useProgram(program);gl.enable(gl.DEPTH_TEST);
  gl.uniformMatrix4fv(loc.vp,false,vp);gl.uniform3fv(loc.eye,back);gl.uniform1f(loc.isGrid,0);
  for(const v of visuals){const l=tree.get(v.name),mesh=meshes[v.mesh],c=l.body?v.color:l.warning?v.color.map((x,i)=>.36*x+[.51,.27,.035][i]):l.valid?v.color.map((x,i)=>.48*x+[.08,.36,.31][i]):v.color.map((x,i)=>.10*x+[.73,.77,.74][i]);gl.uniformMatrix4fv(loc.model,false,mul(l.m,v.origin));gl.uniform3fv(loc.base,c);
   setAttr(loc.pos,mesh.p);setAttr(loc.norm,mesh.n);gl.bindBuffer(gl.ELEMENT_ARRAY_BUFFER,mesh.i);gl.drawElements(gl.TRIANGLES,mesh.count,gl.UNSIGNED_SHORT,0)}
 }else{
  const corners=[[.14,.085,.042],[-.14,.085,.042],[-.14,-.085,.042],[.14,-.085,.042]].map(p=>project(body(p)));
  ctx.fillStyle='#819e96';ctx.beginPath();corners.forEach(([x,y],i)=>i?ctx.lineTo(x,y):ctx.moveTo(x,y));ctx.closePath();ctx.fill();line([...corners,corners[0]],'#52756a',2);
 }
 for(const leg of Object.keys(legs)){const t=leg.toLowerCase(),j=n=>t+'_'+n+'_joint',foot=meta.feet[leg],f=tree.get(foot.link),points=['hip','thigh','calf'].map(k=>pivots.get(j(k))).concat([pt(f.m,foot.xyz)]);
  for(let i=0;i<3;i++){const link=tree.get(limits.get(j(['hip','thigh','calf'][i])).child),p0=project(points[i]),p1=project(points[i+1]);
   if(!gl||!link.valid)line([p0,p1],link.warning?'#b66b17':link.valid?'#197b6d':'#87958c',link.valid?4:1.5,link.valid?[]:[4,5]);
   if(!gl){ctx.fillStyle=link.valid?'#177d6b':'#89958b';ctx.beginPath();ctx.arc(p0[0],p0[1],3.2,0,2*Math.PI);ctx.fill()}}
  const hip=project(points[0]);if(view!=='side'||leg[1]==='R')label(leg,[hip[0]+(leg[1]==='R'?4:-4),hip[1]-8], '#3b5350');
 }
 const head=project(body([.25,0,.10])),tail=project(body([.16,0,.10]));if(Math.hypot(head[0]-tail[0],head[1]-tail[1])>10){line([tail,head],'#397869');label('机头 +X',[head[0],head[1]-4],'#236859')}
}
function camera(v){view=v;if(v==='front'){yaw=0;pitch=0}if(v==='side'){yaw=-Math.PI/2;pitch=0}if(v==='orbit'){yaw=-.98;pitch=.38}
 document.querySelectorAll('[data-view]').forEach(b=>b.setAttribute('aria-pressed',String(b.dataset.view===v)));put('viewBadge',({front:'机头正视',side:'右侧视图',orbit:'整机斜视',free:'自由视角'})[v]);queue()}
const touches=new Map();let span=0;const dist=()=>{const [a,b]=Array.from(touches.values());return b?Math.hypot(a[0]-b[0],a[1]-b[1]):0};
const changeZoom=x=>{zoom=Math.min(2.5,Math.max(.5,x));queue()};
over.addEventListener('pointerdown',e=>{touches.set(e.pointerId,[e.clientX,e.clientY]);over.setPointerCapture(e.pointerId);span=dist()});
over.addEventListener('pointermove',e=>{const p=touches.get(e.pointerId);if(!p)return;touches.set(e.pointerId,[e.clientX,e.clientY]);if(touches.size>1){const d=dist();if(span>3&&d>3)changeZoom(zoom*d/span);span=d;return}
 yaw-=(e.clientX-p[0])*.009;pitch=Math.max(-1.4,Math.min(1.4,pitch+(e.clientY-p[1])*.008));camera('free')});
for(const key of ['pointercancel','pointerup','lostpointercapture'])over.addEventListener(key,e=>{touches.delete(e.pointerId);span=dist()});
over.addEventListener('wheel',e=>{e.preventDefault();changeZoom(zoom*Math.exp(-Math.sign(e.deltaY)*.1))},{passive:false});
over.addEventListener('keydown',e=>{if(!['ArrowLeft','ArrowRight','ArrowUp','ArrowDown'].includes(e.key))return;e.preventDefault();yaw+=e.key==='ArrowLeft'?-10*deg:e.key==='ArrowRight'?10*deg:0;pitch=Math.max(-1.4,Math.min(1.4,pitch+(e.key==='ArrowUp'?10*deg:e.key==='ArrowDown'?-10*deg:0)));camera('free')});
document.querySelectorAll('[data-view]').forEach(b=>b.onclick=()=>camera(b.dataset.view));$('zoomIn').onclick=()=>changeZoom(zoom*1.2);$('zoomOut').onclick=()=>changeZoom(zoom/1.2);$('homeView').onclick=()=>{zoom=1;camera('orbit')};
if(window.ResizeObserver)new ResizeObserver(queue).observe(stage);window.addEventListener('resize',queue);
canvas.addEventListener('webglcontextlost',e=>{e.preventDefault();canvas.style.visibility='hidden';bones()});
function buildInputs(){
 const html=M.bindings.map(b=>{const key=b.leg+'-'+b.joint;return '<tr'+(b.joint==='hip'?' class="legStart"':'')+'><th scope="row">'+legs[b.leg]+' '+b.leg+' · '+b.port+'</th><td>'+axes[b.joint]+' / '+b.id+'</td><td id="raw-'+key+'">—</td><td id="delta-'+key+'">—</td><td id="angle-'+key+'">—</td><td><select id="sign-'+key+'" aria-label="'+legs[b.leg]+axes[b.joint]+'假设正方向" disabled><option value="1">+1</option><option value="-1">−1</option></select></td><td id="state-'+key+'">等待读数</td></tr>'});
 $('jointRows').innerHTML=html.join('');
 $('kneeInputs').innerHTML=Object.entries(legs).map(([k,n])=>'<fieldset><legend>'+n+' '+k+'</legend><label>实测 ∠HKF (°)<input type="number" min="0" max="180" step="any" id="opening-'+k+'" placeholder="待量" aria-label="'+n+'实测夹角"></label><button type="button" id="applyOpening-'+k+'" disabled>应用到'+n+'</button><output id="openingResult-'+k+'">等本腿实测角</output><details><summary>高级输入</summary><label>直接填模型膝角 °<input type="number" step="any" id="knee-'+k+'" placeholder="未知"></label><label>外传动比<input id="ratio-'+k+'" type="number" min="0.001" step="any" value="2"></label></details></fieldset>').join('');
 for(const l of Object.keys(legs)){
  const f=$('opening-'+l),alt=$('knee-'+l);
  f.oninput=()=>{measured.delete(l);alt.value='';put('foldStorageMsg','编辑后请应用到这条腿。');update()};
  alt.oninput=()=>{measured.delete(l);f.value='';update()};
  $('applyOpening-'+l).onclick=()=>applyOpening(l);
 }
 $('saveFolds').onclick=()=>{
  if(!storageKey||!measured.size||Object.keys(legs).some(paintFold))return;
  try{const text=localStorage.getItem(storageKey),out=new Map(text?savedAngles(text):[]);
   // Editing or clearing a field in the tab cannot erase a previously saved leg.
   for(const [l,v] of measured)out.set(l,v.alpha);
   localStorage.setItem(storageKey,JSON.stringify({schema:1,binding:recordIdentity.binding,angles:Object.fromEntries(out)}));
   hasStored=true;put('foldStorageMsg','本浏览器已保存 '+out.size+' 条腿的手量夹角。')}
  catch(e){put('foldStorageMsg','无法保存。请核对浏览器权限或先清除不匹配的旧记录。当前标签页仍可使用。')}
 };
 $('clearFolds').onclick=()=>{for(const l of Object.keys(legs))resetFold(l);demo=false;
  try{if(storageKey)localStorage.removeItem(storageKey);hasStored=false;put('foldStorageMsg','本页及此参考对应的本机实测角已清除。')}
  catch(e){put('foldStorageMsg','本页已清空，浏览器未允许删除本机记录。')}update()};
 for(const x of document.querySelectorAll('#kneeInputs input,#jointRows select')){x.addEventListener('input',update);x.addEventListener('change',update)}
}
function rowUpdate(json,started){
 const parsed=M.validateSnapshot(json),next=new Map();
 for(const b of M.bindings){const r=parsed.get(b.name);if(!M.frameIsFresh(r))continue;
  let seen=started-r.age_ms;const old=previous.get(b.name);
  if(old&&old.seq===r.frame_seq){
   if(old.value!==r.raw_rad){previous.set(b.name,{seq:r.frame_seq,seen:-Infinity,value:NaN});continue}seen=Math.min(seen,old.seen);
  }else if(old&&r.frame_seq<old.seq){previous.set(b.name,{seq:r.frame_seq,seen:-Infinity,value:r.raw_rad});continue}
  next.set(b.name,{row:{...r,age_ms:0},seen});previous.set(b.name,{seq:r.frame_seq,seen,value:r.raw_rad});
 }
 rows=next;calProblem='';
}
let lastImu;
function acceptImu(json,started){
 const q=M.snapshotImu(json);if(!q){imu=null;imu0=null;return}
 let seen=started-json.age_ms;
 if(lastImu&&json.frame_ts===lastImu.ts){seen=Math.min(seen,lastImu.seen);
  if(q.some((x,i)=>x!==lastImu.q[i]))seen=-Infinity;
 }else if(lastImu&&(json.frame_ts<lastImu.ts||seen-lastImu.seen>=1000)){imu0=null;if(json.frame_ts<lastImu.ts)seen=-Infinity}
 lastImu={seen,ts:json.frame_ts,q};imu={seen,json:{...json,age_ms:0}};
}
function imuNow(now){return imu?M.snapshotImu(imu.json,now-imu.seen):null}
function rpyFrom(q){const [w,x,y,z]=q;return [Math.atan2(2*(w*x+y*z),1-2*(x*x+y*y)),Math.asin(Math.max(-1,Math.min(1,2*(w*y-x*z)))),Math.atan2(2*(w*z+x*y),1-2*(y*y+z*z))]}
function update(){
 if(operatorEmbed){
  const t=operatorPacket?.t,elapsed=operatorPacket?performance.now()-operatorPacket.seen:Infinity;
  const fresh=(age)=>Number.isFinite(age)&&age>=0&&age+elapsed<1000;
  let count=0;
  for(const [i,b] of M.bindings.entries()){
   const age=t?.joint_age_ms?.[i], q=t?.q_rad?.[i],ok=Number.isFinite(q)&&fresh(age);
   if(ok)count++;
   const lim=limits.get(b.name);
   estimates.set(b.name,{angleRad:ok?q:null,outsideSim:!!(ok&&lim&&(q<lim.lower||q>lim.upper))});
  }
  const g=t?.gravity_body,n=Array.isArray(g)&&g.length===3&&g.every(Number.isFinite)?Math.hypot(...g):0;
  const hasTilt=fresh(t?.imu_age_ms)&&n>=.95&&n<=1.05;
  const quat=t?.quat_wxyz,qn=Array.isArray(quat)&&quat.length===4&&quat.every(Number.isFinite)?Math.hypot(...quat):0;
  const orientation=hasTilt&&qn>=.9&&qn<=1.1;
  if(orientation){rootRotation=M.quatMatrix(quat.map(v=>v/qn))}
  else if(hasTilt){
   const pitch=Math.asin(Math.max(-1,Math.min(1,g[0]/n))),roll=Math.atan2(-g[1],-g[2]);
   const cp=Math.cos(pitch/2),sp=Math.sin(pitch/2),cr=Math.cos(roll/2),sr=Math.sin(roll/2);
   rootRotation=M.quatMatrix([cp*cr,cp*sr,sp*cr,-sp*sr]);
  }else rootRotation=I();
  stage.dataset.imu=orientation?'sensor':hasTilt?'tilt':'fixed';stage.dataset.liveJoints=String(count);
  put('poseModeBadge',count+' / 12 关节有新数据 · '+(orientation?'IMU 姿态':hasTilt?'IMU 倾角':'等待 IMU'));
  const sig=JSON.stringify([rootRotation,Array.from(estimates.values())]);if(sig!==signature){signature=sig;queue()}
  return;
 }
 if(!M||!$('sign-FR-hip'))return;
 const now=performance.now(),preview=$('preview').checked,cad=$('cadFold').checked;let fresh=0,count=0,warnings=0;
 const reasons={sign_unknown:'方向待核',fold_unknown:'收拢角待填',reference:'缺少参考',out_of_range:'超出模型范围',invalid_ratio:'传动比无效',invalid:'数据无效',unavailable:'无新角度',estimate:'试算',turn_ambiguous:'圈数或参考不一致，暂停显示',branch_unknown:'超出膝几何分支，核对方向或圈数',cad_unknown:'缺少匹配的 CAD 结果'};
 stage.dataset.foldMode=cad?'cad':'strict';stage.dataset.display=staticCad?'static':'live';
 put('poseModeBadge',staticCad?'静态 CAD 贴近姿势':!preview?'实时读数 · 参考轮廓':cad?'实时 · CAD 收拢估算':'实时 · 严格仿真范围');
 put('cadSummary',rigid?'收拢时的模型膝角 / 两段夹角 ∠HKF\n'+Object.keys(legs).map(l=>l+'　'+radText(rigid[l].model_rad)+' / '+rigid[l].opening_deg.toFixed(2)+'°').join('\n')+'\n按刚体网格估算，忽略软包、形变和载荷。':rigidError||'正在匹配当前机械模型的收拢角');
 $('cadShape').disabled=!rigid||!cad;$('cadShape').setAttribute('aria-pressed',String(staticCad));put('cadShape',staticCad?'返回实时姿态':'查看静态 CAD 贴近姿势');
 let pendingCount=0;
 for(const l of Object.keys(legs))if(paintFold(l))pendingCount++;
 $('saveFolds').disabled=!storageKey||!measured.size||!!pendingCount;$('clearFolds').disabled=!hasStored&&!measured.size&&!pendingCount&&!Object.keys(legs).some(l=>$('knee-'+l).value);
 for(const b of M.bindings){const k=b.leg+'-'+b.joint,r=rows.get(b.name),lim=limits.get(b.name),isCalf=b.joint==='calf',field=$('knee-'+b.leg),hit=measured.get(b.leg),geoField=$('opening-'+b.leg),pending=!hit&&(!!geoField.value||geoField.validity.badInput),free=isCalf&&!hit&&!pending&&!field.value&&!field.validity.badInput,isExample=free&&demo&&lim,c=rigid?.[b.leg],useCad=free&&cad&&c;
  const opts={elapsedMs:r?now-r.seen:0,sign:preview&&lim?Number($('sign-'+k).value):null,
   foldedRad:isCalf?(hit?hit.rad:field.value?field.valueAsNumber*deg:useCad?c.model_rad:isExample?fallbackQ(lim):null):null,
   cadDisplay:!!(cad&&rigid),cadAnchor:c,
   ratio:isCalf?$('ratio-'+b.leg).valueAsNumber:1};
  const est=M.estimate(b,refs.get(b.name),r?.row,opts,lim);estimates.set(b.name,est);
  if(est.rawRad!==null)fresh++;if(est.angleRad!==null)count++;
  let state=est.reason==='estimate'&&useCad?'CAD 收拢估算 · 方向假设':est.reason==='estimate'&&isExample?'示例膝角试算':est.reason==='estimate'&&isCalf&&hit?'实测收拢角 · 方向假设':est.reason==='estimate'&&isCalf?'手填模型角 · 方向假设':est.reason==='fold_unknown'&&pending?'实测输入未应用':est.reason==='fold_unknown'&&cad&&!c?'缺少匹配的 CAD 结果':reasons[est.reason]||'未知';
  if(est.outsideSim){warnings++;state+=' · 超出仿真范围'}
  if(useCad&&Number.isFinite(est.angleRad)&&(b.leg[1]==='R'?1:-1)*(est.angleRad-c.model_rad)<-.1*deg)
   state+=' · 已越过预测贴近点，核对方向';
  if(isCalf&&preview&&Number.isFinite(est.angleRad)){
   const prev=['hip','thigh'].find(j=>!Number.isFinite(estimates.get(b.leg.toLowerCase()+'_'+j+'_joint')?.angleRad));
   if(prev)state+=' · '+axes[prev]+'无有效估算，整段灰色';
  }
  put('raw-'+k,radText(est.rawRad));put('delta-'+k,radText(est.deltaRad));put('angle-'+k,radText(est.angleRad));put('state-'+k,state);
  $('sign-'+k).disabled=!preview;$('angle-'+k).className=est.angleRad===null?'suspended':est.outsideSim?'extrap':'signal';
 }
 stage.dataset.liveJoints=String(count);put('motorCount',fresh+' / 12');$('motorCount').title=calProblem||'新鲜的电机输出轴角';
 put('modeStatus',(staticCad?'图中只显示模型收拢对照，机身固定。下表仍是实时读数。 ':!preview?'未启用试算。灰色腿部是参考轮廓。':(cad?'CAD 收拢估算。当前超出仿真范围的关节 '+warnings+' 个，橙色肢段仅供观察。':demo?'整机试算 · 尚无输入的小腿使用模型范围中点示意。':'严格范围预览。尚无收拢角的小腿保持灰色。')+' 可估算 '+count+' / 12 个关节。')+' 已应用实测收拢角 '+measured.size+' / 4 条腿。');
 $('demo').setAttribute('aria-pressed',String(demo));
 const q=imuNow(now);if(!q)imu0=null;
 $('imuDirect').disabled=!q&&!imuDirect;$('imuDirect').setAttribute('aria-pressed',String(imuDirect));
 $('imuReset').disabled=!q;$('imuClear').disabled=!imu0&&!imuDirect;put('imuStatus',q?'在线':'无新姿态');
 const rpy=q?rpyFrom(q):[];['roll','pitch','yaw'].forEach((s,i)=>put(s,radText(rpy[i])));
 const rel=imu0&&q?M.relativeQuat(imu0,q):null,rootQ=imuDirect?q:rel;
 rootRotation=rootQ?M.quatMatrix(rootQ):I();stage.dataset.imu=imuDirect&&q?'sensor':rel?'relative':'fixed';
 put('imuMode',imuDirect?(q?'IMU 当前姿态试算 · 须传感器与机身轴对齐，且 IMU 的世界坐标系与视图一致。航向取 IMU 自身参考。':'IMU 当前姿态预览等待新帧。机身暂时固定，有新数据后恢复。'):rel?'机身相对朝向 · 假设传感器轴与机身轴一致，无绝对航向对准。':q?'机身固定。可按 IMU 当前姿态预览，或以此刻为参考观察相对转动。':'暂无有效姿态。机身固定显示。');
 const sig=JSON.stringify([staticCad,rootRotation,Array.from(estimates.values(),e=>[e.angleRad,!!e.outsideSim])]);if(sig!==signature){signature=sig;queue()}
}
$('cadFold').onchange=()=>{demo=false;staticCad=false;if($('cadFold').checked)$('preview').checked=true;update()};
$('cadShape').onclick=()=>{if(rigid&&$('cadFold').checked){staticCad=!staticCad;update()}};
$('preview').onchange=()=>{demo=false;staticCad=false;update()};$('demo').onclick=()=>{staticCad=false;$('cadFold').checked=false;demo=!demo;$('preview').checked=true;if(demo&&!imu0)imuDirect=true;update()};
$('imuDirect').onclick=()=>{if(imuDirect||imuNow(performance.now())){imuDirect=!imuDirect;imu0=null}update()};
$('imuReset').onclick=()=>{const q=imuNow(performance.now());if(q){imu0=q.slice();imuDirect=false}update()};
$('imuClear').onclick=()=>{imu0=null;imuDirect=false;update()};
const timers=new Set(),controllers=new Set();let check=null;
function stop(){gen++;for(const t of timers)clearTimeout(t);timers.clear();for(const c of controllers)c.abort();controllers.clear();clearInterval(check);rows.clear();imu=null;imu0=null;update()}
async function poll(kind,g){
 if(g!==gen||document.hidden)return;
 const started=performance.now(),c=new AbortController();controllers.add(c);const abort=setTimeout(()=>c.abort(),1000);
 try{const resp=await fetch(kind==='motors'?'/api/calibration':'/api/imu',{cache:'no-store',signal:c.signal});if(!resp.ok)throw Error('遥测服务未响应');
  const data=await resp.json();if(g!==gen)return;if(kind==='motors')rowUpdate(data,started);else acceptImu(data,started);
 }catch(e){if(g===gen){if(kind==='motors'){rows.clear();calProblem=e.message}else{imu=null;imu0=null}}}
 finally{clearTimeout(abort);controllers.delete(c);if(g===gen&&!document.hidden){update();const t=setTimeout(()=>{timers.delete(t);poll(kind,g)},Math.max(30,(kind==='motors'?250:200)-(performance.now()-started)));timers.add(t)}}
}
function startPoll(){if(document.hidden)return;const g=++gen;poll('motors',g);poll('imu',g);check=setInterval(update,100);queue()}
async function jsonFile(url){const r=await fetch(url,{cache:'no-store'});if(!r.ok)throw Error(url);return r.json()}
async function loadGeometry(){
 try{prepare(await jsonFile('./model.json'));armFoldStorage();loadRigid();bones();for(const k of Object.keys(legs)){const j=limits.get(k.toLowerCase()+'_calf_joint'),f=$('knee-'+k);f.title='URDF 范围 '+radText(j.lower)+' 至 '+radText(j.upper)}
  try{const r=await fetch('./model.bin');if(!r.ok)throw Error('mesh');buildGL(await r.arrayBuffer())}catch(e){bones()}
  update();queue();
 }catch(e){renderer='error';stage.dataset.renderer=renderer;put('renderStatus','模型不可用');$('sceneError').hidden=false;put('sceneError','无法载入机械模型，编码器与 IMU 读数仍可查看。')}
}
async function loadReference(){try{const embedded=$('live-embedded-references'),j=embedded?JSON.parse(embedded.textContent):await jsonFile('./live_references.json');refs=M.validateReference(j);put('refStatus','已载入 12 个关节的单次摆位参考。');
 const hashes=[j.sources?.calf?.sha256,j.sources?.hip_thigh?.sha256];if(hashes.every(h=>typeof h==='string'&&/^[a-f0-9]{64}$/.test(h))){
  recordIdentity={id:hashes.join('.'),binding:JSON.stringify(M.bindings.map(b=>[b.name,b.port,b.id,refs.get(b.name).raw_rad,j.legs[b.leg].joints[b.joint].recorded_at]))};armFoldStorage()}
 }
 catch(e){refs.clear();put('refStatus','参考文件无法核对，暂停模型角估算。')}update()}
if(!M){put('renderStatus','姿态计算模块不可用');return}buildInputs();loadGeometry();
if(operatorEmbed){
 window.addEventListener('message',e=>{
  if(e.origin!==location.origin || e.source!==window.parent || e.data?.type!=='v67-control-pose')return;
  operatorPacket={t:e.data.telemetry,seen:performance.now()};update();
 });
 check=setInterval(update,150);update();
 // Leaving the page discards posture even if restored from the navigation cache.
 window.addEventListener('pagehide',()=>{operatorPacket=null;update()});
 return;
}
loadReference();startPoll();
document.addEventListener('visibilitychange',()=>{stop();if(!document.hidden)startPoll()});window.addEventListener('pagehide',stop);window.addEventListener('pageshow',e=>{if(e.persisted&&!document.hidden){stop();startPoll()}});
})();

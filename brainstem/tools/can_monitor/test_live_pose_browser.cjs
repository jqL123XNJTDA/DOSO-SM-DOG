// End-to-end, isolated from hardware. Run with Node 22+ and CHROME_BIN (or Chrome on Windows).
'use strict';
const assert = require('node:assert/strict');
const fs = require('node:fs'), http = require('node:http'), path = require('node:path'), os = require('node:os');
const {spawn} = require('node:child_process');
const root = path.join(__dirname, 'calibration_model');
const assets = '/calibration-model/', bundled = process.argv.includes('--bundle');
const entry = bundled ? '/pose/' : assets + 'live.html';
const wiring = {FR:['spi1.1',6,1], FL:['spi1.1',6,4], RR:['spi4.0',2,1], RL:['spi4.1',3,1]};
const keys = ['hip','thigh','calf'];
const reference = JSON.parse(fs.readFileSync(path.join(__dirname,'../../../calibration_records/v67-12-joint-references-20261208T221536Z.json'),'utf8'));
const raw = Object.fromEntries(Object.keys(wiring).flatMap(l=>keys.map(k=>[l+'-'+k,reference.legs[l].joints[k].raw_rad])));
const mock = {offset:{},off:new Set(),stale:new Set(),freeze:new Set(),roll:0,imuOff:false,fail:false};
const counters = {}, sleep = ms => new Promise(r=>setTimeout(r,ms));
let seq=3000;
function calibration(){
 return {ttl_ms:1000, joints:Object.entries(wiring).flatMap(([leg,[spi,port,start]])=>keys.map((joint,i)=>{
   const k=leg+'-'+joint,on=!mock.off.has(k);
   if(!mock.freeze.has(k) || counters[k]===undefined) counters[k]=++seq;
   return {leg,spi,port:'CAN '+port,joint,id:start+i,state:on?'online':'unavailable',
    age_ms: on?(mock.stale.has(k)?1200:10):null,frame_seq:on?counters[k]:null,raw_rad:on?raw[k]+(mock.offset[k]||0):null};
 })).reverse()};
}
function imu(){
 if(mock.imuOff) return {state:'no_data',sample:null,age_ms:null,frame_ts:null,source:'board_telemetry'};
 const a=mock.roll*Math.PI/180/2;
 return {state:'online',age_ms:8,frame_ts:Date.now()/1000-.008,hz:100,baud:115200,source:'board_telemetry',
  port:'/dev/ttyUSB0',sample:{quat_wxyz:[Math.cos(a),Math.sin(a),0,0],rpy_deg:[mock.roll,0,0],gyro_dps:[0,0,0],accel_g:[0,0,1]}};
}
// Inspect actual GL draw calls. A changing label/overlay cannot change these geometry signatures.
function glProbe(){
 const rec=window.__poseGL={frame:[], models:[],count:0,large:false};
 for(const ctor of [window.WebGLRenderingContext, window.WebGL2RenderingContext]){
  if(!ctor) continue;
  const p=ctor.prototype, locs=new WeakMap(), matrices=new Map();
  const hook=(name,wrapper)=>{const orig=p[name];if(typeof orig==='function') p[name]=wrapper(orig)};
  hook('getUniformLocation',f=>function(program,name){const l=f.call(this,program,name);if(l)locs.set(l,name);return l});
  hook('uniformMatrix4fv',f=>function(l,t,values,...args){if(l)matrices.set(locs.get(l),Array.from(values,x=>Math.round(1e5*x)).join(','));return f.call(this,l,t,values,...args)});
  hook('clear',f=>function(mask){if(mask&this.COLOR_BUFFER_BIT){rec.frame=[];rec.models=[]}return f.call(this,mask)});
  hook('drawElements',f=>function(mode,count,...args){
   if(mode===this.TRIANGLES){rec.count++;rec.large||=count>=3000;rec.frame.push(count+'/'+Array.from(matrices.values()).join('/'));
    if(matrices.has('model'))rec.models.push({count,m:matrices.get('model').split(',').map(v=>Number(v)/1e5)})}
   return f.call(this,mode,count,...args);
  });
 }
}
async function run(){
 const requests=[],denied=[],err=[];
 const server=http.createServer((req,res)=>{
  const url=new URL(req.url,'http://localhost');
  requests.push([req.method,url.pathname]);
  res.setHeader('Cache-Control','no-store');
  if(req.method!=='GET'){res.writeHead(405);return res.end()}
  if(bundled && url.pathname===entry){
   res.setHeader('Content-Type','text/html; charset=utf-8');
   return res.end(fs.readFileSync(path.join(__dirname,'pose.html')));
  }
  if(url.pathname==='/api/calibration'||url.pathname==='/api/imu'){
   res.setHeader('Content-Type','application/json');
   if(mock.fail){res.writeHead(503);return res.end('{}')}
   return res.end(JSON.stringify(url.pathname==='/api/imu'?imu():calibration()));
  }
  const file=url.pathname.slice(assets.length);
  if(url.pathname.startsWith(assets)&&/^[a-z][\w.-]*\.(html|js|css|json|bin|webp)$/.test(file) && fs.existsSync(path.join(root,file))){
   res.setHeader('Content-Type',({html:'text/html; charset=utf-8',js:'text/javascript',json:'application/json',css:'text/css',bin:'application/octet-stream',webp:'image/webp'})[file.split('.').pop()]);
   if(file==='model.json' && mock.badCadPair){
    const mismatched=JSON.parse(fs.readFileSync(path.join(root,file),'utf8'));
    mismatched.urdfSha256='0'.repeat(64);return res.end(JSON.stringify(mismatched));
   }
   return res.end(fs.readFileSync(path.join(root,file)));
  }
  if(url.pathname==='/favicon.ico'){res.writeHead(204);return res.end()}
  res.writeHead(404);res.end();
 });
 await new Promise((r,j)=>{server.once('error',j);server.listen(0,'127.0.0.1',r)});
 const base='http://127.0.0.1:'+server.address().port;
 const profile=fs.mkdtempSync(path.join(os.tmpdir(),'v67-live-e2e-'));
 let chrome,sock,rpc;
 try{
  const exe=process.env.CHROME_BIN||(process.platform==='win32'?'C:/Program Files/Google/Chrome/Application/chrome.exe':'chromium');
  chrome=spawn(exe,['--headless=new','--no-first-run','--no-default-browser-check','--disable-background-networking',
   '--disable-sync','--disable-extensions','--use-angle=swiftshader','--enable-unsafe-swiftshader','--no-proxy-server',
   '--host-resolver-rules=EXCLUDE 127.0.0.1, EXCLUDE localhost, MAP * ~NOTFOUND','--user-data-dir='+profile,
   '--window-size=1280,960','--remote-debugging-port=0','about:blank'],{windowsHide:true,stdio:'ignore'});
  let launchError,page;
  chrome.on('error',e=>{launchError=e});
  for(let n=0;n<150&&!page;n++){
   if(launchError)throw launchError;
   if(chrome.exitCode!==null)throw Error('Chrome exited with code '+chrome.exitCode);
   try{const port=fs.readFileSync(path.join(profile,'DevToolsActivePort'),'utf8').split(/\r?\n/)[0];
    page=(await (await fetch('http://127.0.0.1:'+port+'/json/list')).json()).find(x=>x.type==='page')}catch{}
   if(!page)await sleep(100);
  }
  assert(page,'isolated browser unavailable');
  sock=new WebSocket(page.webSocketDebuggerUrl);
  await new Promise((r,j)=>{sock.onopen=r;sock.onerror=j});
  const jobs=new Map();let next=0;
  rpc=(method,params={})=>new Promise((r,j)=>{const id=++next;jobs.set(id,[r,j]);sock.send(JSON.stringify({id,method,params}))});
  sock.onmessage=({data})=>{const msg=JSON.parse(data);
   if(jobs.has(msg.id)){const [r,j]=jobs.get(msg.id);jobs.delete(msg.id);msg.error?j(Error(msg.error.message)):r(msg.result)}
   if(msg.method==='Runtime.exceptionThrown')err.push(msg.params.exceptionDetails.exception?.description||msg.params.exceptionDetails.text);
   if(msg.method==='Fetch.requestPaused'){
    const {requestId,request}=msg.params;
    if(request.url.startsWith(base+'/')||request.url.startsWith('data:')||request.url.startsWith('blob:'))rpc('Fetch.continueRequest',{requestId}).catch(()=>{});
    else{denied.push(request.url);rpc('Fetch.failRequest',{requestId,errorReason:'BlockedByClient'}).catch(()=>{})}
   }
  };
  const js=async expression=>{const r=await rpc('Runtime.evaluate',{expression,returnByValue:true});if(r.exceptionDetails)throw Error(r.exceptionDetails.exception?.description||r.exceptionDetails.text);return r.result.value};
  const wait=async (expression,tag)=>{
   for(let n=0;n<90;n++){if(await js(expression))return;await sleep(125)}
   throw Error('Timeout '+(tag||expression)+' | '+JSON.stringify(await js('({s:document.getElementById("stage")?.dataset,body:document.body?.innerText.slice(0,1600),calls:window.__poseGL?.count})'))+' | requests '+JSON.stringify(requests.slice(-12))+' | errors '+JSON.stringify(err));
  };
  const el=id=>'document.getElementById('+JSON.stringify(id)+')';
  const idText=id=>el(id)+'?.textContent.trim()';
  const degree=(id,n)=>'Math.abs(Number((' + idText(id) + '||"x").replace("−","-").match(/[-+]?\\d+(?:\\.\\d+)?/)?.[0])-('+n+'))<0.15';
  const click=id=>js(el(id)+'.click()');
  const fill=(id,v)=>js('(()=>{const e='+el(id)+';e.value='+JSON.stringify(String(v))+';e.dispatchEvent(new Event("input",{bubbles:true}));e.dispatchEvent(new Event("change",{bubbles:true}))})()');
  const signature=()=>js('window.__poseGL.frame.join("|")');
  const waitGeometry=async (previous,tag)=>{for(let i=0;i<45;i++){const cur=await signature();if(cur&&cur!==previous)return;await sleep(120)}throw Error('3D matrices did not change for '+tag)};
  const stage=name=>el('stage')+'.dataset.'+name;
  const strict=async()=>{
   if(await js(el('cadFold')+'.checked'))await click('cadFold');
   if(await js(el('preview')+'.checked'))await click('preview');
   await click('imuClear');
   await wait(stage('foldMode')+'==="strict"','explicit strict mode');
  };
  await rpc('Runtime.enable');await rpc('Page.enable');await rpc('Fetch.enable',{patterns:[{urlPattern:'*'}]});
  await rpc('Page.addScriptToEvaluateOnNewDocument',{source:'('+glProbe+')()'});
  await rpc('Emulation.setDeviceMetricsOverride',{width:1280,height:960,deviceScaleFactor:1,mobile:false});
  const nav=await rpc('Page.navigate',{url:base+entry});assert(!nav.errorText,nav.errorText);
  await wait('document.getElementById("stage")?.dataset.renderer==="webgl" && window.__poseGL.large && window.__poseGL.frame.length>0','rendered CAD meshes');
  await wait(degree('delta-FR-thigh',0),'reference displacement');
  // Independent distal surface contact calculation on the original STL triangles.
  // The left/right model axes are mirrored. Motor reference poses have different raw angles.
  const rigid={FR:-.13533,FL:.13558,RR:-.13533,RL:.13558};
  await wait(stage('foldMode')+'==="cad" && '+stage('drivenLinks')+'==="12"','full no-measurement read-only preview');
  assert(await js(el('cadFold')+'.checked && '+el('preview')+'.checked'));
  for(const [leg,q] of Object.entries(rigid)){
   await wait(degree('angle-'+leg+'-calf',q));
   assert.match(await js(idText('state-'+leg+'-calf')),/CAD/);
  }
  await wait('window.__poseGL.models.filter(({count,m})=>count===15285 && Math.abs(m[8]-Math.sin(-0.13545*Math.PI/180))<0.00012).length===4','all four actual meshes rotate to the independent mirrored hard-surface contact anchor');
  mock.offset['FR-hip']=-75*Math.PI/180;mock.offset['RL-hip']=-64*Math.PI/180;
  mock.offset['RR-calf']=18*Math.PI/180;
  await wait(degree('angle-FR-hip',-75)+' && '+degree('angle-RL-hip',-64)+' && '+degree('angle-RR-calf',rigid.RR+9)+' && '+stage('drivenLinks')+'==="12"','display sensible out-of-training-range estimates without dropping the leg');
  assert.match(await js(idText('state-FR-hip')),/范围|范围外|窗口|越限/);
  mock.offset['FL-calf']=2*Math.PI;
  await wait('/—|未知/.test('+idText('angle-FL-calf')+') && '+stage('drivenLinks')+'==="11"','suspicious full turn cannot be silently wrapped or drawn');
  assert(await js(degree('delta-FL-calf',360)),'still show raw motor displacement');
  mock.off.add('FR-hip');
  await wait(stage('drivenLinks')+'==="8" && /—|未知/.test('+idText('raw-FR-hip')+')','no CAD pose fused through an offline upstream axis');
  await click('cadShape');
  await wait(stage('display')+'==="static" && window.__poseGL.models.filter(({count,m})=>count===15285 && Math.abs(m[8]-Math.sin(-.13545*Math.PI/180))<.00012).length===4','static folded comparison uses the four CAD contacts even with offline encoders');
  assert.match(await js(idText('raw-FR-hip')),/—|未知/,'static comparison must not fabricate telemetry');
  assert(await js(degree('angle-RR-calf',rigid.RR+9)),'raw live table should remain independent of static picture');
  await click('cadShape');await wait(stage('display')+'==="live" && '+stage('drivenLinks')+'==="8"','return to live geometry');
  mock.off.clear();mock.offset={};
  await wait(stage('drivenLinks')+'==="12" && '+degree('delta-FL-calf',0),'recover no-measurement viewer');
  await strict();
  assert.match(await js(idText('angle-FR-calf')),/—|待|未知/);
  // Leave all other legs at their own exported values. The synthetic FR hip has a +12° displacement.
  mock.offset['FR-hip']=12*Math.PI/180;
  await wait(degree('delta-FR-hip',12));
  for(const l of ['FL','RR','RL'])assert(await js(degree('delta-'+l+'-hip',0)),'mixed up shared CAN IDs');
  await click('preview');await fill('sign-FR-hip','1');await wait(degree('angle-FR-hip',12));
  const beforeHip=await signature();
  mock.offset['FR-hip']=24*Math.PI/180;await wait(degree('angle-FR-hip',24));
  await waitGeometry(beforeHip,'joint displacement');
  // V67's FR hip has axis (-1,0,0) and a zero visual transform. Require the observed CAD
  // part at the front-right pivot to rotate by -24° about model X, not simply any pixel change.
  await wait('window.__poseGL.models.some(({count,m})=>count===39528 && Math.abs(m[12]-.13)<.0001 && Math.abs(m[13]+.058)<.0001 && Math.abs(m[6]+Math.sin(24*Math.PI/180))<.0001)','FR hip signed URDF-axis world matrix');
  await fill('sign-FR-hip','-1');await wait(degree('angle-FR-hip',-24));
  assert.match(await js(idText('angle-FR-calf')),/—|待|未知/,'folded observation alone cannot determine knee angle');
  await fill('knee-FR',60);await fill('ratio-FR',2);
  await wait(degree('angle-FR-calf',60),'manual folded knee at its reference');
  mock.offset['FR-calf']=16*Math.PI/180;
  await wait(degree('angle-FR-calf',68),'2:1 output-shaft to knee conversion');
  await wait('window.__poseGL.models.some(({count,m})=>count===15285 && Math.abs(m[0]-Math.cos(68*Math.PI/180))<.0001 && Math.abs(m[8]-Math.sin(68*Math.PI/180))<.0001)','knee rotates the URDF calf mesh');
  const beforeCamera=await signature();await js('document.querySelector("[data-view=front]").click()');await waitGeometry(beforeCamera,'front camera');
  // Verify that rotating the IMU changes 3D geometry, independently from the camera and motor readings.
  const rootRoll=n=>'window.__poseGL.models.some(({count,m})=>count===148068 && Math.abs(m[5]-Math.cos('+n+'*Math.PI/180))<.0001 && Math.abs(m[6]-Math.sin('+n+'*Math.PI/180))<.0001)';
  mock.roll=27;await wait(degree('roll',27));
  await wait(rootRoll(0),'disabled IMU does not rotate base');
  await click('imuDirect');await wait(stage('imu')+'==="sensor" && '+rootRoll(27),'existing nonzero tilt immediately applied to CAD without resetting');
  await click('imuReset');await wait(stage('imu')+'==="relative" && '+rootRoll(0),'zero at current tilt');
  const beforeRoll=await signature();mock.roll=35;await wait(rootRoll(8),'relative roll with tilted starting orientation');await waitGeometry(beforeRoll,'relative IMU roll');
  mock.imuOff=true;await wait(stage('imu')+'==="fixed" && '+rootRoll(0),'offline IMU removed');
  mock.imuOff=false;await wait(degree('roll',35));assert.equal(await js(stage('imu')),'fixed','expired relative baseline was reused');
  await click('imuDirect');await wait(stage('imu')+'==="sensor" && '+rootRoll(35),'current IMU after source recovered');
  mock.imuOff=true;await wait(stage('imu')+'==="fixed" && '+rootRoll(0)+' && '+idText('roll')+'==="—"','direct IMU removed on stale');
  mock.imuOff=false;await wait(stage('imu')+'==="sensor" && '+rootRoll(35),'direct orientation resumes with fresh readings');
  await click('imuClear');await wait(stage('imu')+'==="fixed" && '+rootRoll(0));
  mock.off.add('FL-thigh');await wait('/—|断|离线|未知/.test('+idText('raw-FL-thigh')+')','single offline joint');
  assert(await js(degree('angle-FR-hip',-24)),'loss of FL thigh blanked independent leg');
  mock.stale.add('RR-hip');await wait('/—|断|离线|未知/.test('+idText('raw-RR-hip')+')','stale age');
  mock.freeze.add('FR-hip');await wait('/—|断|离线|未知/.test('+idText('raw-FR-hip')+')','repeated frozen frame must expire');
  mock.fail=true;await wait('/—|断|离线|未知/.test('+idText('raw-RL-calf')+')','telemetry fetch failure');
  mock.fail=false;mock.off.clear();mock.stale.clear();mock.freeze.clear();mock.imuOff=false;
  await wait(degree('angle-FR-hip',-24),'recovery after telemetry disconnect');
  await click('demo');await wait(stage('drivenLinks')+'==="12" && '+stage('imu')+'==="sensor" && '+rootRoll(35),'explicit example drives all limbs and current IMU orientation');
  assert.match(await js(idText('state-RL-calf')),/示例/);
  mock.off.add('FL-hip');await wait(stage('drivenLinks')+'==="9"','missing hip makes that entire kinematic chain unresolved');
  assert(await js(degree('raw-FL-thigh',raw['FL-thigh']*180/Math.PI)),'healthy downstream encoder must remain available as raw data');
  mock.off.clear();await wait(stage('drivenLinks')+'==="12"');
  if(process.argv.includes('--preview-png')){
   await js('document.querySelector("[data-view=orbit]").click();window.scrollTo(0,0)');
   await js('document.querySelector("header strong").textContent="模拟遥测 · 界面测试"');await sleep(250);
   const {data}=await rpc('Page.captureScreenshot',{format:'png'});
   const out=path.resolve(__dirname,'../../../tmp/v67-live-simulated-preview.png');
   fs.writeFileSync(out,Buffer.from(data,'base64'));console.log('Synthetic screenshot:',out);
  }
  // Only this disposable profile sees the following hypothetical caliper angles.
  const img='document.querySelector("#kneeOptions .measureGuide img")';
  await wait(img+'?.complete && '+img+'.naturalWidth>=300','fold-angle landmark illustration decoded');
  const measureLegs=Object.keys(wiring), alphas={FR:61.25,FL:68.5,RR:83.75,RL:95.15};
  const anchors=Object.fromEntries(measureLegs.map(l=>[l,(l.endsWith('R')?1:-1)*(alphas[l]-21.105879214647)]));
  const unmapped=id=>'/—|未知/.test('+idText(id)+')';
  mock.offset['FR-calf']=0;
  await fill('opening-FR',20);await wait(el('applyOpening-FR')+'.disabled && '+unmapped('angle-FR-calf'),'out-of-range angle cannot silently use active demo midpoint');
  assert.match(await js(idText('openingResult-FR')),/q 约 -1\.11°.*超出模型.*不截到限位/,'out-of-range extrapolation is shown diagnostically, without silently clamping');
  await fill('opening-FR',alphas.FR);await wait('!'+el('applyOpening-FR')+'.disabled && '+unmapped('angle-FR-calf'),'only an explicit apply sets measured anchor');
  await click('applyOpening-FR');await wait(degree('angle-FR-calf',anchors.FR) + ' && '+el('demo')+'.getAttribute("aria-pressed")==="false"');
  await rpc('Page.reload',{ignoreCache:true});await wait(el('opening-FR')+'?.value==="" && '+degree('delta-FR-calf',0),'unsaved measurement does not survive reload');
  for(const l of measureLegs){
   await fill('opening-'+l,alphas[l]);await click('applyOpening-'+l);await wait(degree('angle-'+l+'-calf',anchors[l]),'paired recorded raw angle and measured anchor '+l);
   assert.match(await js(idText('state-'+l+'-calf')),/实测/);
  }
  await click('demo');await wait(stage('drivenLinks')+'==="12"');
  for(const l of measureLegs) assert(await js(degree('angle-'+l+'-calf',anchors[l])),'demo overwrote measured '+l);
  for (const [i,l] of measureLegs.entries()) mock.offset[l+'-calf']=(i+1)*4*Math.PI/180;
  for (const [i,l] of measureLegs.entries()) await wait(degree('angle-'+l+'-calf',anchors[l]+(i+1)*2),'independent live / 2 scale '+l);
  await fill('sign-FL-calf','-1');await wait(degree('angle-FL-calf',anchors.FL-4),'negative encoder direction with measured left anchor');
  mock.off.add('RR-hip');await wait('/灰色/.test('+idText('state-RR-calf')+') && '+degree('angle-RR-calf',anchors.RR+6),'explicit upstream loss while local measured angle stays valid');
  mock.off.clear();await wait(stage('drivenLinks')+'==="12"');
  await fill('opening-FR',179);await wait(el('applyOpening-FR')+'.disabled && '+el('saveFolds')+'.disabled && '+unmapped('angle-FR-calf'),'invalid replacement clears stale estimated anchor and blocks save');
  await fill('opening-FR',alphas.FR);await click('applyOpening-FR');await click('saveFolds');
  const saved=await js('Object.keys(localStorage).filter(k=>k.startsWith("v67.fold-opening.")).map(k=>JSON.parse(localStorage[k]))');
  assert.equal(saved.length,1);assert.deepEqual(saved[0].angles,alphas);assert.deepEqual(Object.keys(saved[0]).sort(),['angles','binding','schema']);
  await rpc('Page.reload',{ignoreCache:true});await wait('/恢复 4/.test('+idText('foldStorageMsg')+')','saved angles reload');
  await wait(stage('foldMode')+'==="cad" && '+degree('angle-FL-calf',anchors.FL+4),'expressly saved physical opening takes priority over rigid CAD default');
  assert.match(await js(idText('state-FL-calf')),/实测/);
  await strict();
  assert(await js(el('sign-FL-calf')+'.value==="1"'),'direction hypotheses must not be stored');
  assert(await js('Number('+el('opening-FL')+'.value)==='+alphas.FL));
  await click('preview');await wait(degree('angle-FL-calf',anchors.FL+4),'persisted only the physical angle');
  await click('clearFolds');await wait(unmapped('angle-FR-calf')+' && '+el('opening-FL')+'.value==="" && !Object.keys(localStorage).some(k=>k.startsWith("v67.fold-opening."))','explicit clear removes persisted and current angles');
  await rpc('Emulation.setDeviceMetricsOverride',{width:390,height:844,deviceScaleFactor:1,mobile:true});
  await wait('document.documentElement.scrollWidth<=392','mobile viewport fits');
  // Browsers with GPU/WebGL disabled must still have fresh telemetry and live 2D FK.
  await rpc('Page.addScriptToEvaluateOnNewDocument',{source:'const real=HTMLCanvasElement.prototype.getContext;HTMLCanvasElement.prototype.getContext=function(type,...args){return type.includes("webgl")?null:real.call(this,type,...args)};'});
  await rpc('Page.reload',{ignoreCache:true});
  await wait('document.getElementById("stage")?.dataset.renderer==="skeleton"','no-WebGL fallback');
  await wait(degree('delta-FR-hip',24),'telemetry in no-WebGL fallback');
  await wait(stage('foldMode')+'==="cad" && '+stage('drivenLinks')+'==="12"','skeleton fallback also supports the default rigid preview');
  mock.badCadPair=true;
  await rpc('Page.reload',{ignoreCache:true});
  await wait('/不一致/.test('+idText('cadSummary')+') && '+el('cadShape')+'.disabled && '+unmapped('angle-FR-calf'),'refuse mismatched CAD contact provenance');
  assert(await js(degree('delta-FR-hip',24)),'CAD error must not blank encoder telemetry');
  assert(requests.some(r=>r[1]===assets+'model.bin')&&requests.some(r=>r[1]===assets+'model.json'),'URDF mesh bundle never requested');
  assert(requests.every(([method,url])=>method==='GET' && (!url.startsWith('/api/') || ['/api/imu','/api/calibration'].includes(url))),'non-passive HTTP calls');
  assert.deepEqual(denied,[]);assert.deepEqual(err,[]);
  console.log('PASS: four mirrored rigid-contact CAD anchors and mesh matrices, no-measurement default, bounded extrapolation vs full turns, strict view, real opening precedence, signed 2:1 encoder changes, IMU, stale/fallback recovery and simulated GET only.');
 }finally{
  if(rpc&&sock?.readyState===WebSocket.OPEN)await Promise.race([rpc('Browser.close').catch(()=>{}),sleep(750)]);
  if(sock)sock.close();
  if(chrome&&chrome.exitCode===null){chrome.kill();await sleep(200)}
  server.closeAllConnections();await new Promise(r=>server.close(r));
  if(path.dirname(profile)===os.tmpdir()&&path.basename(profile).startsWith('v67-live-e2e-')){
   fs.rmSync(profile,{recursive:true,force:true,maxRetries:4,retryDelay:120});
  }
 }
}
run().catch(e=>{console.error(e);process.exitCode=1});

// End-to-end DOM and CAD tests. All routes served from a loopback HTTP fixture; no hardware IO.
'use strict';
const assert=require('node:assert/strict'),http=require('node:http'),fs=require('node:fs'),path=require('node:path'),os=require('node:os');
const {spawn}=require('node:child_process');
const sleep=ms=>new Promise(r=>setTimeout(r,ms));
const q=[0,-.5,.65,0,.5,-.65,0,-.6,.75,0,.6,-.75];
const state={state:'IDLE',ready:false,reasons:['安装方向尚未逐轴核实'],csrf:'fixture-csrf',start_nonce:null,can_reset:false,disable_confirmed:false,stop_pending:false,disable_ack:Array(12).fill(false),
 telemetry:{q_rad:q,joint_age_ms:Array(12).fill(11),imu_age_ms:6,joints_online:12,speed_rad_s:.02,gravity_body:[0,0,-1]}};
const expected={'/control/':['control.html','text/html; charset=utf-8'],'/control/pose/':['pose.html','text/html; charset=utf-8'],
 '/calibration-model/model.json':['calibration_model/model.json','application/json'],'/calibration-model/model.bin':['calibration_model/model.bin','application/octet-stream']};
async function test(){
 const requests=[],invalid=[],cmds=[],external=[];let down=false,readDown=false,postFail='',delayStart=0,base,serve;
 serve=http.createServer((req,res)=>{
  const u=new URL(req.url,base);requests.push([req.method,u.pathname]);
  function send(code,body){res.writeHead(code,{'Content-Type':'application/json','Cache-Control':'no-store'});res.end(JSON.stringify(body))}
  if(req.method==='GET'&&expected[u.pathname]){
   const [name,mime]=expected[u.pathname];res.writeHead(200,{'Content-Type':mime});fs.createReadStream(path.join(__dirname,name)).pipe(res);return;
  }
  if(req.method==='GET'&&u.pathname==='/api/control/state'){send(down||readDown?503:200,down||readDown?{error:'模拟通讯故障'}:state);return}
  if(req.method==='POST'&&u.pathname.startsWith('/api/control/')){
   let buf='';req.on('data',x=>{buf+=x});req.on('end',async()=>{
    const cmd=u.pathname.split('/').pop(),data=JSON.parse(buf);cmds.push(cmd);
    if(req.headers['origin']!==base||req.headers['x-csrf-token']!==state.csrf||!req.headers['content-type']?.startsWith('application/json'))invalid.push('invalid POST headers');
    if(down||postFail===cmd)return send(503,{error:'模拟请求故障'});
    if(cmd==='start'){
     if(!data.start_nonce||data.start_nonce!=='fixture-start-only-when-ready')invalid.push('missing/invalid start nonce');
     if(!state.ready)return send(409,{error:'自检未通过'});
     if(delayStart)await sleep(delayStart);
     Object.assign(state,{state:'RISING',ready:false,reasons:[],disable_confirmed:false});
     send(200,{ok:true,lease:'lease-local-fixture'});return;
    }
    if(cmd==='heartbeat'){
     if(data.lease!=='lease-local-fixture')invalid.push('bad lease');
     send(200,{ok:true});return
    }
    if(cmd==='stop'){
     Object.assign(state,{state:'TRIPPED',ready:false,start_nonce:null,can_reset:false,disable_confirmed:false,stop_pending:true,disable_ack:Array(12).fill(false),reasons:['等待电机回报']});return send(200,{ok:true})
    }
    if(cmd==='reset'){
     assert.equal(state.can_reset,true);Object.assign(state,{state:'IDLE',ready:true,start_nonce:'fixture-start-only-when-ready',can_reset:false,disable_confirmed:false,stop_pending:false,disable_ack:Array(12).fill(false),reasons:[]});return send(200,{ok:true})
    }
    invalid.push('unknown action '+cmd);send(400,{error:'unknown'});
   });return;
  }
  res.writeHead(404);res.end();
 });
 await new Promise((r,j)=>{serve.once('error',j);serve.listen(0,'127.0.0.1',r)});
 base='http://127.0.0.1:'+serve.address().port;
 const temp=fs.mkdtempSync(path.join(os.tmpdir(),'v67-control-fixture-'));let chrome,ws,rpc;
 try{
  const exe=process.env.CHROME_BIN||(process.platform==='win32'?'C:/Program Files/Google/Chrome/Application/chrome.exe':'chromium');
  chrome=spawn(exe,['--headless=new','--no-first-run','--no-default-browser-check','--disable-background-networking','--disable-sync','--disable-extensions','--no-proxy-server','--use-angle=swiftshader','--enable-unsafe-swiftshader','--host-resolver-rules=EXCLUDE 127.0.0.1, EXCLUDE localhost, MAP * ~NOTFOUND','--user-data-dir='+temp,'--remote-debugging-port=0','--window-size=1190,950','about:blank'],{windowsHide:true,stdio:'ignore'});
  let err,page;chrome.once('error',e=>{err=e});
  for(let i=0;i<100&&!page;i++){
   if(err)throw err;if(chrome.exitCode!==null)throw Error('Chrome exited with '+chrome.exitCode);
   try{const port=fs.readFileSync(path.join(temp,'DevToolsActivePort'),'utf8').split(/\r?\n/)[0];page=(await(await fetch('http://127.0.0.1:'+port+'/json/list')).json()).find(v=>v.type==='page')}catch{}
   if(!page)await sleep(100);
  }
  assert(page,'local Chrome session unavailable');ws=new WebSocket(page.webSocketDebuggerUrl);await new Promise((r,j)=>{ws.onopen=r;ws.onerror=j});
  let id=0;const pending=new Map(),errors=[];
  rpc=(method,params={})=>new Promise((r,j)=>{pending.set(++id,[r,j]);ws.send(JSON.stringify({id,method,params}))});
  ws.onmessage=({data})=>{const m=JSON.parse(data);
   if(pending.has(m.id)){const [r,j]=pending.get(m.id);pending.delete(m.id);m.error?j(Error(m.error.message)):r(m.result)}
   if(m.method==='Runtime.exceptionThrown')errors.push(m.params.exceptionDetails.exception?.description||m.params.exceptionDetails.text);
   if(m.method==='Fetch.requestPaused'){
    const {requestId,request}=m.params;
    if(request.url.startsWith(base+'/')||/^(data|blob):/.test(request.url))rpc('Fetch.continueRequest',{requestId}).catch(()=>{});
    else{external.push(request.url);rpc('Fetch.failRequest',{requestId,errorReason:'BlockedByClient'}).catch(()=>{})}
   }
  };
  const js=async expression=>{const r=await rpc('Runtime.evaluate',{expression,returnByValue:true});if(r.exceptionDetails)throw Error(r.exceptionDetails.exception?.description||r.exceptionDetails.text);return r.result.value};
  const el=id=>'document.getElementById('+JSON.stringify(id)+')', pose=el('cad')+'.contentDocument?.getElementById("stage")?.dataset';
  const wait=async(query,label)=>{for(let i=0;i<95;i++){if(await js(query))return;await sleep(75)}throw Error('timeout '+label+' | '+JSON.stringify(await js('document.body.innerText.slice(0,1000)'))+' | '+errors)};
  const ready=()=>Object.assign(state,{state:'IDLE',ready:true,commissioned:true,commission_source:'site_attestation',start_nonce:'fixture-start-only-when-ready',reasons:[],can_reset:false,disable_confirmed:false,stop_pending:false,disable_ack:Array(12).fill(false)});
  await rpc('Runtime.enable');await rpc('Page.enable');await rpc('Fetch.enable',{patterns:[{urlPattern:'*'}]});
  await rpc('Page.navigate',{url:base+'/control/'});await wait(pose+'?.drivenLinks==="12" && '+pose+'?.imu==="tilt"','calibrated CAD');
  const canStart=el('start')+'.dataset.mode==="start"',canCheck=el('start')+'.dataset.mode==="check" && !'+el('start')+'.disabled';
  assert(await js(canCheck));assert.equal(await js(el('stop')+'.disabled'),false);assert(await js(el('reasons')+'.innerText.includes("安装方向")'));
  assert.equal(await js(el('motorAngles')+'.textContent'),'12 / 12 在线');
  assert((await js(el('confirmed')+'.textContent')).includes('尚未请求失能'));assert(!(await js(el('confirmed')+'.textContent')).includes('/ 12'));
  assert.deepEqual(cmds,[],'no action on page load');assert(!requests.some(v=>['/api/calibration','/api/imu'].includes(v[1])),'CAD does not grab or poll hardware');
  const getCount=()=>requests.filter(([m,p])=>m==='GET'&&p==='/api/control/state').length,count0=getCount();
  await js(el('start')+'.click()');await wait('!'+el('preflight')+'.hidden && '+el('checkRows')+'.children.length>2 && '+el('action')+'.textContent.includes("只读查询")','read-only check shows individual checks');
  assert(getCount()>count0);assert.deepEqual(cmds,[]);assert(await js(el('checkRows')+'.innerText.includes("姿态")'),'shows starting pose checks');
  // Real pointer held while the board transitions from blocked to ready must keep its initial read-only meaning.
  await js(el('start')+'.dispatchEvent(new PointerEvent("pointerdown",{bubbles:true}))');ready();
  await wait(canStart,'board ready during pointer gesture');
  assert(await js(el('approvalBasis')+'.checkVisibility() && '+el('approvalBasis')+'.innerText.includes("现场确认")'),'site attestation visible before motion');
  await js(el('start')+'.click()');await wait(el('action')+'.textContent.includes("再次点击")','becoming ready after press did not auto-start');
  await wait(canStart,'eligible for later explicit click');assert.deepEqual(cmds,[],'a read-only click is never upgraded into a start');
  Object.assign(state,{ready:false,start_nonce:null,reasons:['安装方向尚未逐轴核实']});await wait(canCheck,'block again');
  state.telemetry.quat_wxyz=[Math.SQRT1_2,0,0,Math.SQRT1_2];
  await wait(pose+'?.imu==="sensor" && '+el('heading')+'.textContent==="90.0°"','full IMU orientation');
  delete state.telemetry.quat_wxyz;
  state.telemetry.joint_age_ms[2]=1300;state.telemetry.imu_age_ms=1300;
  await wait(pose+'?.drivenLinks==="11" && '+pose+'?.imu==="fixed"','stale sensors gray out');
  assert.equal(await js(el('motorAngles')+'.textContent'),'11 / 12 在线 · 1 台未知');
  state.telemetry.joint_age_ms.fill(1500);await wait(el('motorAngles')+'.textContent.includes("未知，暂无新鲜角度")','all motor angles stale even while API responds');
  state.telemetry.joint_age_ms.fill(10);
  state.telemetry.joint_age_ms[2]=5;state.telemetry.imu_age_ms=6;
  await js(el('stop')+'.click()');await wait(el('phase')+'.innerText.includes("锁定") && '+el('action')+'.innerText.includes("收到")','disable even when not ready');
  assert.equal(cmds.at(-1),'stop');assert(await js(el('confirmed')+'.innerText.includes("尚未确认")'));
  assert((await js(el('confirmed')+'.textContent')).includes('0 / 12 已回报'));
  state.disable_ack[4]=true;await wait(el('confirmed')+'.textContent.includes("1 / 12 已回报")','single disable ACK independent of angles');
  assert.equal(await js(el('motorAngles')+'.textContent'),'12 / 12 在线');
  Object.assign(state,{can_reset:true,stop_pending:false,disable_confirmed:true,disable_ack:Array(12).fill(true)});await wait('!'+el('reset')+'.disabled','reset offered');
  assert.equal(await js(el('confirmed')+'.textContent'),'板端已确认全部电机失能');
  await js(el('reset')+'.click()');await wait(canStart,'ready after explicit reset');assert.equal(cmds.at(-1),'reset');
  await js(el('start')+'.click()');await wait(el('phase')+'.innerText.includes("起身")','active');
  assert((await js(el('confirmed')+'.textContent')).includes('运动流程'));assert(!(await js(el('confirmed')+'.textContent')).includes('/ 12'));
  await sleep(900);assert(cmds.filter(x=>x==='heartbeat').length>=2,'owner renews lease');
  await rpc('Page.reload',{ignoreCache:true});await wait(pose+'?.imu==="tilt"','CAD after reload');
  const resumed=cmds.filter(x=>x==='heartbeat').length;await sleep(800);assert.equal(cmds.filter(x=>x==='heartbeat').length,resumed,'reload never recovers lease');
  assert.equal(cmds.filter(x=>x==='start').length,1,'no auto start');
  await js(el('stop')+'.click()');await wait(el('phase')+'.innerText.includes("锁定")','other tab can stop');
  ready();await wait(canStart,'ready for race');delayStart=400;
  await js(el('start')+'.click()');await sleep(35);await js(el('stop')+'.click()');
  await sleep(1200);assert.equal(state.state,'TRIPPED','a late successful start reply invokes another stop');assert.equal(cmds.at(-1),'stop');
  ready();delayStart=0;await wait(canStart,'ready for telemetry loss');await js(el('start')+'.click()');
  await wait(el('phase')+'.innerText.includes("起身")','active before state loss');readDown=true;
  await wait(el('action')+'.innerText.includes("停止心跳")','losing GET state cancels heartbeat');
  const lostHeartbeats=cmds.filter(x=>x==='heartbeat').length;readDown=false;
  await sleep(800);assert.equal(cmds.filter(x=>x==='heartbeat').length,lostHeartbeats,'lease cannot survive a telemetry loss');
  await js(el('stop')+'.click()');await wait(el('phase')+'.innerText.includes("锁定")','stop after telemetry loss');
  ready();await wait(canStart,'ready for disconnect');down=true;
  await wait(canCheck+' && '+el('net')+'.dataset.ok==="false" && '+pose+'?.liveJoints==="0"','disconnect fail closed');
  assert((await js(el('motorAngles')+'.textContent')).includes('未知'));assert((await js(el('confirmed')+'.textContent')).includes('未知'));
  const before=cmds.slice();await js(el('start')+'.click()');await wait(el('action')+'.textContent.includes("读取失败")','unknown state remains check-only');
  assert.deepEqual(cmds,before);assert(await js('Array.from('+el('checkRows')+'.children).every(row=>row.dataset.status==="unknown")'));
  await js(el('stop')+'.click()');await wait(el('action')+'.innerText.includes("硬件急停")','unconfirmed stop warning');
  await rpc('Emulation.setDeviceMetricsOverride',{width:375,height:750,deviceScaleFactor:1,mobile:true});
  assert(await js('document.documentElement.scrollWidth<=window.innerWidth+1'),'mobile horizontal layout');
  await js('window.scrollTo(0,document.body.scrollHeight)');await wait('!'+el('quickStop')+'.hidden','stop follows scrolling');
  assert.deepEqual(external,[]);assert.deepEqual(invalid,[]);assert.deepEqual(errors,[]);
  console.log('PASS: no implicit action; measured 12-axis CAD and IMU; stale/ready gates, independent stop, reset, lease, reload and start/stop race via loopback fixture.');
 }finally{
  if(rpc&&ws?.readyState===WebSocket.OPEN)await Promise.race([rpc('Browser.close').catch(()=>{}),sleep(900)]);
  ws?.close();if(chrome&&chrome.exitCode===null){chrome.kill();await sleep(220)}
  serve.closeAllConnections();await new Promise(r=>serve.close(r));
  if(path.dirname(temp)===os.tmpdir()&&path.basename(temp).startsWith('v67-control-fixture-'))fs.rmSync(temp,{recursive:true,force:true,maxRetries:5,retryDelay:140});
 }
}
test().catch(e=>{console.error(e);process.exitCode=1});

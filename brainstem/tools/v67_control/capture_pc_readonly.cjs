/* Read-only screenshot. CDP only allows the one local login POST and dashboard GETs. */
const {spawn}=require('node:child_process'),fs=require('node:fs'),os=require('node:os'),path=require('node:path'),assert=require('node:assert/strict');
(async()=>{const base='http://127.0.0.1:18145',url=fs.readFileSync(0,'utf8').trim();
assert(/^http:\/\/127\.0\.0\.1:18145\/_local\/open#[\da-f.]+$/.test(url),'local login only');
assert(process.argv.length===2||(process.argv.length===3&&['--check-click','--live-window','--ready-no-click'].includes(process.argv[2])),'unsupported capture mode');
const liveWindow=process.argv[2]==='--live-window',checkClick=liveWindow||process.argv[2]==='--check-click',readyOnly=process.argv[2]==='--ready-no-click';
const filename=readyOnly?'control-ready-no-click.png':liveWindow?'control-live-window.png':checkClick?'control-click-test.png':'control-web.png';
const out=path.resolve(__dirname,'../../../calibration_records/supported_stand',filename);
const directory=fs.mkdtempSync(path.join(os.tmpdir(),'v67-pc-screen-'));const sleep=ms=>new Promise(r=>setTimeout(r,ms));
const ch=spawn(process.env.CHROME_BIN||'C:/Program Files/Google/Chrome/Application/chrome.exe',['--headless=new','--remote-debugging-pipe','--no-first-run','--no-default-browser-check','--disable-extensions','--disable-sync','--disable-background-networking','--no-proxy-server','--use-angle=swiftshader','--enable-unsafe-swiftshader','--host-resolver-rules=EXCLUDE 127.0.0.1, MAP * ~NOTFOUND','--user-data-dir='+directory,'about:blank'],{windowsHide:true,stdio:['ignore','ignore','ignore','pipe','pipe']});
let buf='',id=0,auth=0,blocked=0,unexpectedWrites=0,meshHTTP=0,stateGets=0;const counts={};const pend=new Map(),get=new Set(['/_local/open','/control/','/api/control/state','/control/pose/?control=1','/calibration-model/model.json','/calibration-model/model.bin','/calibration-model/rigid_fold.json','/calibration-model/fold_landmarks.webp','/favicon.ico']);
const send=(method,params={},sessionId)=>new Promise((ok,no)=>{pend.set(++id,[ok,no]);ch.stdio[3].write(JSON.stringify({id,method,params,sessionId})+'\x00')});
ch.stdio[4].setEncoding('utf8');ch.stdio[4].on('data',v=>{buf+=v;let i;while((i=buf.indexOf('\x00'))>=0){let m=JSON.parse(buf.slice(0,i));buf=buf.slice(i+1);if(pend.has(m.id)){const [ok,no]=pend.get(m.id);pend.delete(m.id);m.error?no(Error(m.error.message)):ok(m.result)}
 if(m.method==='Network.requestWillBeSent'){
    const r=m.params.request;
    if(r.method!=='GET'&&!(r.method==='POST'&&r.url===base+'/_local/session'))unexpectedWrites++;
 }
 if(m.method==='Network.responseReceived' && m.params.response.url===base+'/calibration-model/model.bin')meshHTTP=m.params.response.status; if(m.method==='Fetch.requestPaused'){
    const {requestId,request}=m.params,u=new URL(request.url),pth=u.pathname+u.search;
    const login=u.origin===base&&pth==='/_local/session'&&request.method==='POST'&&auth===0;
    const permitted=login||(u.origin===base&&request.method==='GET'&&get.has(pth))||(['data:','blob:'].includes(u.protocol)&&request.method==='GET');
    if(login)auth++;
    if(permitted&&u.origin===base&&request.method==='GET'&&pth==='/api/control/state')stateGets++;
    if(permitted){counts[request.method]=(counts[request.method]||0)+1;send('Fetch.continueRequest',{requestId},m.sessionId).catch(()=>{});}
    else {blocked++;send('Fetch.failRequest',{requestId,errorReason:'BlockedByClient'},m.sessionId).catch(()=>{})}
 } }});
const deadline=setTimeout(()=>{ch.kill();process.exitCode=1;console.error('Read-only capture timed out')},35000);
try{const target=await send('Target.createTarget',{url:'about:blank'});const {sessionId}=await send('Target.attachToTarget',{targetId:target.targetId,flatten:true});
const rpc=(m,p={})=>send(m,p,sessionId);await rpc('Page.enable');await rpc('Network.enable');
await rpc('Network.setBlockedURLs',{urls:['*/api/control/start*','*/api/control/stop*','*/api/control/reset*','*/api/control/heartbeat*']});
await rpc('Fetch.enable',{patterns:[{urlPattern:'*'}]});
const js=async(expression)=>{const r=await rpc('Runtime.evaluate',{expression,returnByValue:true,awaitPromise:true});
  if(r.exceptionDetails)throw Error('Page evaluation failed during read-only capture');return r.result.value};
await rpc('Emulation.setDeviceMetricsOverride',{width:1420,height:1150,deviceScaleFactor:1,mobile:false});
await rpc('Page.navigate',{url});let state;
for(let i=0;i<140;i++){await sleep(90);let res=await rpc('Runtime.evaluate',{expression:`(()=>{const get=id=>document.getElementById(id),stage=get('cad')?.contentDocument?.getElementById('stage');const cn=stage?.querySelector('#liveCanvas'),col=document.querySelector('.columns');return {canvas:!!(cn&&cn.getContext('webgl')&&!cn.getContext('webgl').isContextLost()&&cn.checkVisibility({checkVisibilityCSS:true})&&cn.width>0&&cn.height>0),renderer:stage?.dataset.renderer,segments:stage?.dataset.drivenLinks,imu:stage?.dataset.imu,layout:col?getComputedStyle(col).display:null,path:location.pathname,online:get('online')?.innerText,phase:get('phase')?.innerText,age:get('imuAge')?.innerText,roll:get('roll')?.innerText,pitch:get('pitch')?.innerText,tilt:get('tilt')?.innerText,startDisabled:get('start')?.disabled,link:get('net')?.innerText,blockers:get('reasons')?.innerText?.slice(0,600),valid:location.hash===''&&!document.documentElement.innerText.includes('Basic ')}})()`,returnByValue:true});state=res.result.value;
if(state?.path==='/control/'&&state?.segments==='12'&&state?.imu==='sensor'&&state.renderer==='webgl'&&state.canvas&&meshHTTP===200&&state.layout==='grid')break}
if(state?.layout!=='grid'||state?.segments!=='12'||state?.path!=='/control/'||state.renderer!=='webgl'||!state.canvas||meshHTTP!==200||state.imu!=='sensor'||!state.valid)throw Error('State not ready: '+JSON.stringify(state));
let report=null;
if(readyOnly){
  for(let i=0;i<10;i++){
    report=await js(`(async()=>{const r=await fetch('/api/control/state',{cache:'no-store'});if(!r.ok)return null;
      const s=await r.json(),b=document.getElementById('start'),basis=document.getElementById('approvalBasis');
      return {phase:s.state,ready:s.ready,active:s.active,commissioned:s.commissioned,source:s.commission_source,
        live:s.live_preflight?.passed===true,nonceIssued:typeof s.start_nonce==='string'&&s.start_nonce.length>0,
        online:s.telemetry?.joints_online,allDisabled:s.telemetry?.enabled?.length===12&&s.telemetry.enabled.every(x=>x===false),
        hasReadyButton:b?.dataset.mode==='start'&&b.disabled===false&&b.checkVisibility()&&b.innerText.trim()==='一键启动站立',
        basisShown:basis?.checkVisibility()===true&&basis.innerText.includes('现场确认'),blockers:s.reasons}})()`);
    if(report?.ready&&report.hasReadyButton&&report.basisShown)break;
    await sleep(160);
  }
  assert(report&&report.phase==='IDLE'&&report.ready===true&&report.active===false&&report.commissioned===true&&report.source==='site_attestation'&&report.nonceIssued&&report.live&&report.online===12&&report.allDisabled&&report.hasReadyButton&&report.basisShown&&report.blockers?.length===0,'No complete current ready state: '+JSON.stringify(report));
}
if(checkClick){
  const g0=stateGets;
  // Validate fresh board state and the actual label inside the page before the click. Never print tokens.
  const before=await js(`(async()=>{const res=await fetch('/api/control/state',{cache:'no-store'});
    if(!res.ok)return false;const s=await res.json(),b=document.querySelector('#start[data-mode="check"]'),p=document.querySelector('#preflight');
    if(s.ready!==false||s.active!==false||s.start_nonce!==null||!b||b.disabled||!b.innerText.includes('仅检查')||!p||!p.hidden)return false;
    const w=s.live_preflight;
    if(${liveWindow}&&(!w||!['passed','timing','blocked','unknown'].includes(w.state)||typeof w.passed!=='boolean'||w.required_s!==0.5))return false;
    b.click();return {ready:s.ready,commissioned:s.commissioned,window:w?{state:w.state,passed:w.passed,elapsed_s:w.elapsed_s,required_s:w.required_s}:null}})()`);
  assert(before&&before.ready===false,'Skipped click: board or page did not establish check-only mode');
  for(let i=0;i<60;i++){
    report=await js(`(()=>{const p=document.querySelector('#preflight');return {visible:!!p&&!p.hidden&&p.checkVisibility(),
      stamp:document.querySelector('#checkStamp')?.innerText,button:document.querySelector('#start')?.dataset.mode,
      rows:[...document.querySelectorAll('#checkRows > li')].map(r=>({name:r.querySelector('strong')?.innerText,status:r.dataset.status,text:r.innerText.trim()}))}})()`);
    if(report.visible&&report.stamp&&report.rows?.length&&report.rows.some(r=>r.status==='fail'||r.status==='pending'))break;
    await sleep(110)
  }
  assert(report.visible&&report.stamp&&report.button==='check'&&report.rows?.length>=3,'check-only report not rendered');
  assert(report.rows.every(r=>['pass','fail','pending','unknown'].includes(r.status)&&r.text),'invalid check-only item');
  assert(report.rows.some(r=>['pending','fail'].includes(r.status)&&/验收|校验|核验|标定/.test(r.text)),'field evidence blocker missing');
  assert(report.rows.some(r=>/起身姿态|起始姿态/.test(r.text)),'measured start-pose check missing');
  if(liveWindow){
    const field=report.rows.find(r=>r.name==='实机验收依据'||r.name==='历史实机验收记录'),win=report.rows.find(r=>r.name==='板端实时状态连续 0.5 秒'),permission=report.rows.find(r=>r.name==='本次启动许可');
    assert(field&&win&&permission,'missing distinct live-window, acceptance or permission rows');
    assert(permission.status!=='pass','disabled check-only state cannot show granted motion permission');
    if(before.commissioned===false)assert(field.status!=='pass','missing historical evidence was marked passed');
    report.beforeClick=before;
  }
  assert(stateGets>=g0+2,'no new GET for the click');
}
await sleep(200);const {cssContentSize:box}=await rpc('Page.getLayoutMetrics');const {data}=await rpc('Page.captureScreenshot',{format:'png',captureBeyondViewport:true,clip:{x:0,y:0,width:Math.ceil(box.width),height:Math.ceil(box.height),scale:1}});
assert.equal(auth,1,'expected exactly one local login');
assert.equal(unexpectedWrites,0,'rejected a write attempt to a non-login endpoint');
assert.equal(blocked,0,'a request was blocked by the read-only capture');
fs.writeFileSync(out,Buffer.from(data,'base64'));console.log(JSON.stringify({state,report,meshHTTP,requested:counts,stateGets,localSessionPosts:auth,blocked,boardPosts:unexpectedWrites,output:out,pixels:[box.width,box.height]}));
}finally{clearTimeout(deadline);await Promise.race([send('Browser.close').catch(()=>{}),sleep(800)]);ch.kill();await sleep(200);
if(path.dirname(directory)===os.tmpdir()&&path.basename(directory).startsWith('v67-pc-screen-'))fs.rmSync(directory,{recursive:true,force:true,maxRetries:5,retryDelay:120})}
})().catch(e=>{console.error(e.message);process.exitCode=1});



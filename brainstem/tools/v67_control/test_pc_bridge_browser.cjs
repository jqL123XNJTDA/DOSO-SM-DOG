// Only used by test_pc_bridge.py with a mock upstream and a temporary browser profile.
const {spawn}=require('node:child_process'),fs=require('node:fs'),os=require('node:os'),path=require('node:path'),assert=require('node:assert/strict');
(async()=>{const url=fs.readFileSync(0,'utf8').trim();if(!/^http:\/\/127\.0\.0\.1:\d+\/_local\/open#[\da-f.]+$/.test(url))throw Error('fixture only');
const directory=fs.mkdtempSync(path.join(os.tmpdir(),'v67-pc-chrome-'));const sleep=ms=>new Promise(r=>setTimeout(r,ms));
const ch=spawn(process.env.CHROME_BIN||'C:/Program Files/Google/Chrome/Application/chrome.exe',['--headless=new','--remote-debugging-pipe','--no-first-run','--no-default-browser-check','--disable-extensions','--disable-sync','--disable-background-networking','--no-proxy-server','--use-angle=swiftshader','--enable-unsafe-swiftshader','--host-resolver-rules=EXCLUDE 127.0.0.1, MAP * ~NOTFOUND','--user-data-dir='+directory,'about:blank'],{windowsHide:true,stdio:['ignore','ignore','ignore','pipe','pipe']});
let buf='',id=0;const pend=new Map();ch.stdio[4].setEncoding('utf8');ch.stdio[4].on('data',v=>{buf+=v;let i;while((i=buf.indexOf('\x00'))>=0){let m=JSON.parse(buf.slice(0,i));buf=buf.slice(i+1);if(pend.has(m.id)){const [ok,no]=pend.get(m.id);pend.delete(m.id);m.error?no(Error(m.error.message)):ok(m.result)}}});
const send=(method,params={},sessionId)=>new Promise((ok,no)=>{pend.set(++id,[ok,no]);ch.stdio[3].write(JSON.stringify({id,method,params,sessionId})+'\x00')});
const deadline=setTimeout(()=>{ch.kill();process.exitCode=1;console.error('Chrome test timed out')},20000);
try{const target=await send('Target.createTarget',{url:'about:blank'});const {sessionId}=await send('Target.attachToTarget',{targetId:target.targetId,flatten:true});
await send('Page.enable',{},sessionId);await send('Page.navigate',{url},sessionId);
let state;
for(let i=0;i<100;i++){await sleep(100);let res=await send('Runtime.evaluate',{expression:`(()=>{const stage=document.getElementById('cad')?.contentDocument?.getElementById('stage');const columns=document.querySelector('.columns');return {n:stage?.dataset.drivenLinks,imu:stage?.dataset.imu,css:columns?getComputedStyle(columns).display:null,hash:location.hash,path:location.pathname,seen:!!sessionStorage.getItem('v67bridge'),onlyCheck:document.getElementById('start')?.dataset.mode==='check'&&!document.getElementById('start')?.disabled,stop:document.getElementById('stop')?.disabled}})()`,returnByValue:true},sessionId);state=res.result.value;if(state?.n==='12'&&state.imu==='sensor')break}
assert.equal(state?.n,'12',JSON.stringify(state));assert.equal(state?.imu,'sensor');assert.equal(state?.css,'grid');assert(state.seen&&state.onlyCheck&&!state.stop);assert.equal(state.hash,'');assert.equal(state.path,'/control/');
console.log('PASS Chrome bridge one-time launcher, origin-bound session, control CSS grid, same-origin real CAD iframe, 12 measured joint segments, IMU, no automatic actuation.');
}finally{clearTimeout(deadline);await Promise.race([send('Browser.close').catch(()=>{}),sleep(800)]);ch.kill();await sleep(200);
if(path.dirname(directory)===os.tmpdir()&&path.basename(directory).startsWith('v67-pc-chrome-'))fs.rmSync(directory,{recursive:true,force:true,maxRetries:4,retryDelay:120})}
})().catch(e=>{console.error(e);process.exitCode=1});

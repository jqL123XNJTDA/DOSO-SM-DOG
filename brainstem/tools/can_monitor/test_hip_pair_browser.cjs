// Run with Node >=22 and CHROME_BIN pointing at Chromium or Google Chrome.
// All telemetry is synthetic. This test serves the dashboard on a random loopback port.
const assert = require('node:assert/strict');
const fs = require('node:fs');
const path = require('node:path');
const os = require('node:os');
const http = require('node:http');
const {spawn} = require('node:child_process');
const sleep = ms => new Promise(resolve => setTimeout(resolve, ms));
const joints = ['hip', 'thigh', 'calf'];
const legs = {
  FR: ['spi1.1', 'CAN 6', 1], FL: ['spi1.1', 'CAN 6', 4],
  RR: ['spi4.0', 'CAN 2', 1], RL: ['spi4.1', 'CAN 3', 1],
};
const jointAngle = (leg,j) => (Object.keys(legs).indexOf(leg) + 1) * 0.5 + joints.indexOf(j) * 0.1;
const mock = {offline: 'FR-thigh', expired: null, frozen: null, lagging: null};
const lastSeq = {};
let seq = 650;
function calibration() {
  return {ttl_ms: 1000, joints: Object.entries(legs).flatMap(([leg,[spi,port,first]]) =>
    joints.map((joint,i) => {
      const key = leg + '-' + joint;
      if (mock.frozen !== key || lastSeq[key] === undefined) lastSeq[key] = ++seq;
      return {leg,spi,port,joint,id:first+i,
        state: mock.offline===key ? 'unavailable' : 'online',
        age_ms: mock.expired===key ? 1500 : mock.lagging===key ? 220 : 8,
        raw_rad: mock.offline===key ? null : jointAngle(leg,joint),
        frame_seq: lastSeq[key]};
    })).reverse()};
}

async function run() {
  const requests = [], errors = [], external = [];
  const server = http.createServer((req,res) => {
    requests.push([req.method,req.url]);
    res.setHeader('cache-control','no-store');
    if (req.url === '/') {
      res.setHeader('content-type','text/html; charset=utf-8');
      return res.end(fs.readFileSync(path.join(__dirname,'index.html')));
    }
    res.setHeader('content-type','application/json');
    if (req.url === '/api/calibration') return res.end(JSON.stringify(calibration()));
    if (req.url === '/api/imu') return res.end(JSON.stringify({state:'waiting'}));
    if (req.url === '/api/status') return res.end(JSON.stringify({fresh:true,imu:{state:'waiting'},
      buses:Object.entries(legs).map(([leg,[spi,port,first]]) => ({leg,spi,port,state:'READY',
      motors:[0,1,2].map(i=>({id:first+i,status:'online',age_s:0,voltage:47}))}))}));
    res.writeHead(404);
    res.end('{}');
  });
  await new Promise((resolve,reject)=>{server.once('error',reject);server.listen(0,'127.0.0.1',resolve)});
  const base = 'http://127.0.0.1:'+server.address().port;
  const temp = fs.mkdtempSync(path.join(os.tmpdir(),'doso-hip-thigh-test-'));
  let chrome, socket, closeBrowser;
  try {
    const exe = process.env.CHROME_BIN || (process.platform==='win32'
      ? 'C:/Program Files/Google/Chrome/Application/chrome.exe' : 'chromium');
    chrome = spawn(exe, ['--headless=new','--no-first-run','--no-default-browser-check',
      '--disable-background-networking','--disable-sync','--disable-extensions','--disable-gpu',
      '--no-proxy-server','--host-resolver-rules=EXCLUDE 127.0.0.1, EXCLUDE localhost, MAP * ~NOTFOUND',
      '--window-size=1280,960','--user-data-dir='+temp,'--remote-debugging-port=0','about:blank'],
      {windowsHide:true,stdio:'ignore'});
    let launchError;
    chrome.on('error',e=>{launchError=e});
    let page;
    for(let i=0;i<150&&!page;i++){
      if (launchError) throw launchError;
      if (chrome.exitCode!==null) throw Error('Chromium exited before opening its isolated profile. Code '+chrome.exitCode);
      try {
        const port = fs.readFileSync(path.join(temp,'DevToolsActivePort'),'utf8').split(/\r?\n/)[0];
        page = (await (await fetch('http://127.0.0.1:'+port+'/json/list')).json()).find(x=>x.type==='page');
      } catch {}
      if (!page) await sleep(100);
    }
    assert(page,'Could not open an isolated Chromium page');
    socket = new WebSocket(page.webSocketDebuggerUrl);
    await new Promise((resolve,reject)=>{socket.onopen=resolve;socket.onerror=reject});
    const pending = new Map();
    let id=0;
    const rpc = (method,params={}) => new Promise((resolve,reject) => {
      pending.set(++id,[resolve,reject]);socket.send(JSON.stringify({id,method,params}));
    });
    socket.onmessage = ({data}) => {
      const msg = JSON.parse(data);
      if(pending.has(msg.id)){
        const [ok,fail] = pending.get(msg.id);pending.delete(msg.id);
        msg.error ? fail(Error(msg.error.message)) : ok(msg.result);
      }
      if(msg.method==='Runtime.exceptionThrown')errors.push(msg.params.exceptionDetails.exception?.description || msg.params.exceptionDetails.text);
      if(msg.method==='Fetch.requestPaused'){
        const url=msg.params.request.url, requestId=msg.params.requestId;
        if(url.startsWith(base+'/') || /^(data:|blob:)/.test(url)){
          rpc('Fetch.continueRequest',{requestId}).catch(()=>{});
        } else {
          external.push(url);rpc('Fetch.failRequest',{requestId,errorReason:'BlockedByClient'}).catch(()=>{});
        }
      }
    };
    closeBrowser = () => Promise.race([rpc('Browser.close').catch(()=>{}),sleep(1000)]);
    const js = async expression => {
      const r = await rpc('Runtime.evaluate',{expression,returnByValue:true});
      if (r.exceptionDetails) throw Error(r.exceptionDetails.exception?.description||r.exceptionDetails.text);
      return r.result.value;
    };
    const el = id => 'document.getElementById('+JSON.stringify(id)+')';
    const wait = async condition => {
      for(let t=0;t<90;t++){if(await js(condition))return;await sleep(100)}
      throw Error('Timed out at '+condition+' | '+await js('[location.href,document.body?.innerText.slice(0,300),'+el('pairProgress')+'?.innerText,'+el('pairMsg')+'?.innerText].join(" | ")')+' | requests: '+JSON.stringify(requests.slice(-5))+' | errors: '+JSON.stringify(errors)+' | blocked: '+JSON.stringify(external));
    };
    const disabled = id => el(id)+'.disabled';
    const click = id => js(el(id)+'.click()');
    const select = leg => js('(()=>{const e='+el('pairLeg')+';e.value='+JSON.stringify(leg)+';e.dispatchEvent(new Event("change",{bubbles:true}))})()');
    await rpc('Runtime.enable');await rpc('Page.enable');await rpc('Fetch.enable',{patterns:[{urlPattern:'*'}]});
    const dl=path.join(temp,'downloads');fs.mkdirSync(dl);
    await rpc('Page.setDownloadBehavior',{behavior:'allow',downloadPath:dl});
    const download = async button => {
      const old = new Set(fs.readdirSync(dl));await click(button);
      for(let i=0;i<70;i++){
        const name = fs.readdirSync(dl).find(s=>s.endsWith('.json')&&!old.has(s));
        if(name)return JSON.parse(fs.readFileSync(path.join(dl,name),'utf8'));
        await sleep(100);
      }
      throw Error('Missing export for '+button);
    };
    const nav=await rpc('Page.navigate',{url:base+'/#hip-thigh-calibration'});assert(!nav.errorText, nav.errorText);
    await wait(el('pairRows')+'?.rows.length===8');
    assert.deepEqual(new Set(await js('Array.from('+el('pairLeg')+'.options,o=>o.value)')),new Set(Object.keys(legs)));
    await select('FR');
    await wait('!'+disabled('cal-FR-hip-ref')+' && '+disabled('cal-FR-thigh-ref'));
    assert.equal(await js(disabled('pairCapture')),true);
    await click('pairCapture');
    assert.equal(await js(disabled('pairExport')),true);
    mock.offline=null;mock.expired='FR-hip';
    await wait(disabled('cal-FR-hip-ref')+' && !'+disabled('cal-FR-thigh-ref'));
    await sleep(800);
    assert.equal(await js(disabled('pairCapture')),true);
    await click('pairCapture');assert.equal(await js(disabled('pairExport')),true);
    mock.expired=null;
    await wait('!'+disabled('pairCapture'));
    mock.frozen='FR-thigh';
    await wait(disabled('cal-FR-thigh-ref')+' && !'+disabled('cal-FR-hip-ref'));
    assert.equal(await js(disabled('pairCapture')),true);
    mock.frozen=null;mock.lagging='FR-thigh';
    await wait('!'+disabled('cal-FR-thigh-ref')+' && !'+disabled('cal-FR-hip-ref'));
    await sleep(1000);
    assert.equal(await js(disabled('pairCapture')),true,'Unsynchronized angles must not be paired');
    mock.lagging=null;
    await wait('!'+disabled('pairCapture'));
    await sleep(700);
    assert.equal(await js(disabled('pairExport')),true);
    console.log('PASS: one missing, explicitly expired, frozen or unsynchronized joint blocks capturing the pair. No samples saved from fresh frames alone.');
    const check = (json, recorded) => {
      assert.equal(json.hardware_zero_written,false);
      assert.equal(json.direction_verified,false);
      assert.equal(json.model_offset_rad,null);
      for(const [leg,[spi,port,id]] of Object.entries(legs)){
        const entry=json.legs[leg], samples=entry.samples;
        assert.deepEqual([entry.spi,entry.port],[spi,port],leg+' port');
        assert.equal(samples.length,recorded.includes(leg)?1:0,leg+' sample count');
        if(!samples.length)continue;
        assert.equal(samples[0].operator_confirmed,true);
        assert.equal(samples[0].frames.length,4);
        for(const [i,j] of ['hip','thigh'].entries()){
          const x=samples[0][j];assert.equal(x.motor_id,id+i,leg+' '+j+' ID');
          assert.deepEqual([x.spi,x.port],[spi,port],leg+' '+j+' hardware mapping');
          assert.equal(new Set(samples[0].frames.map(f=>f[j].frame_seq)).size,4);
          assert(Math.abs(x.raw_rad-jointAngle(leg,j))<1e-6,leg+' '+j+' radians');
          assert(Math.abs(x.raw_deg-jointAngle(leg,j)*180/Math.PI)<0.01,leg+' '+j+' degrees');
          assert(Number.isSafeInteger(x.frame_seq),leg+' '+j+' frame counter');
        }
      }
    };
    const recorded=[];
    for(const leg of ['FL','RR','FR','RL']){
      await select(leg);await wait('!'+disabled('pairCapture'));
      await click('pairCapture');await wait(disabled('pairCapture'));
      await click('pairCapture');
      recorded.push(leg);
      const partial=await download('pairExport');check(partial,recorded);
      assert.equal(await js(el('pairProgress')+'.textContent'),recorded.length+' / 4 条腿 · '+2*recorded.length+' / 8 个关节');
      assert.equal(await js(disabled('foldExport')),true);
    }
    await select('FL');
    assert.equal(await js(disabled('pairCapture')),true);
    assert.equal(await js(disabled('pairRedo')),false);
    console.log('PASS: one click saves one hip/thigh pair per leg, repeated clicks do not duplicate it. Four partial/final exports contain exactly 2/4/6/8 correct motor readings.');
    await wait('!'+disabled('foldCapture'));
    await click('foldCapture');
    const calf=await download('foldExport');
    assert.equal(calf.format,'doso.folded-calf-reference.v1');
    const oldLeg=calf.legs.find(x=>x.leg==='FR');
    assert.equal(oldLeg.id,3);assert.equal(oldLeg.groups[0].records.length,1);
    assert(Math.abs(oldLeg.groups[0].records[0].raw_rad-jointAngle('FR','calf'))<1e-6);
    check(await download('pairExport'),recorded);
    await click('pairRedo');
    await wait('!'+disabled('pairCapture'));
    await click('pairCapture');
    const revised=await download('pairExport');
    assert.deepEqual(revised.legs.FL.samples.map(s=>s.revision),[1,2]);
    assert.equal(revised.legs.RR.samples.length,1);
    assert.equal(await js(el('pairProgress')+'.textContent'),'4 / 4 条腿 · 8 / 8 个关节');
    assert(requests.every(([method])=>method==='GET'));
    const apiCalls = new Set(requests.map(([,url])=>url));
    for(const endpoint of ['/','/api/status','/api/calibration','/api/imu'])assert(apiCalls.has(endpoint));
    assert([...apiCalls].every(x=>['/','/api/status','/api/imu','/api/calibration','/favicon.ico'].includes(x)));
    assert.deepEqual(errors,[]);assert.deepEqual(external,[]);
    console.log('PASS: existing calf capture/export remains separate. No external connections, unexpected endpoints, write requests or JS exceptions.');
  } finally {
    if(closeBrowser)await closeBrowser();
    if(socket)socket.close();if(chrome&&chrome.exitCode===null){chrome.kill();await sleep(300)}
    server.closeAllConnections();await new Promise(resolve=>server.close(resolve));
    if(path.dirname(temp)===os.tmpdir() && path.basename(temp).startsWith('doso-hip-thigh-test-')){
      fs.rmSync(temp,{recursive:true,force:true,maxRetries:5,retryDelay:100});
    }
  }
}
run().catch(e=>{console.error(e);process.exitCode=1});

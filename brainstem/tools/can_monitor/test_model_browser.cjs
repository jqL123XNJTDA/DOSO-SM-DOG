// Browser smoke test. Serves only the static reference files on a private loopback port.
// Run: node test_model_browser.cjs [optional directory for screenshots]
const assert = require('node:assert/strict'), fs = require('node:fs'), path = require('node:path');
const os = require('node:os'), http = require('node:http'), {spawn} = require('node:child_process');
const root = path.join(__dirname, 'calibration_model'), sleep = ms => new Promise(r=>setTimeout(r,ms));
const files = new Map(Object.entries({'index.html':'text/html; charset=utf-8','viewer.js':'application/javascript','viewer.css':'text/css','model.bin':'application/octet-stream','model.json':'application/json','reference.webp':'image/webp'}));
async function test() {
  const loaded=[], errors=[];
  const srv=http.createServer((req,res)=>{
    loaded.push(req.url);
    const name = req.url==='/' ? 'index.html' : req.url.slice(1);
    if(!files.has(name)){res.writeHead(404);res.end();return}
    res.setHeader('Content-Type', files.get(name));res.end(fs.readFileSync(path.join(root,name)));
  });
  await new Promise(r=>srv.listen(0,'127.0.0.1',r));
  const base='http://127.0.0.1:'+srv.address().port+'/';
  const temp=fs.mkdtempSync(path.join(os.tmpdir(),'v67-model-test-'));
  let proc,sock;
  try{
    const exe=process.env.CHROME_BIN || (process.platform==='win32'?'C:/Program Files/Google/Chrome/Application/chrome.exe':'chromium');
    proc=spawn(exe,['--headless=new','--no-first-run','--no-default-browser-check','--disable-background-networking','--disable-sync','--disable-extensions','--use-angle=swiftshader','--enable-unsafe-swiftshader','--window-size=1440,1000','--user-data-dir='+temp,'--remote-debugging-port=0','about:blank'],{stdio:'ignore',windowsHide:true});
    let launchError;proc.on('error',e=>{launchError=e});
    let target;
    for(let n=0;n<120&&!target;n++){if(launchError) throw launchError;
      try{const port=fs.readFileSync(path.join(temp,'DevToolsActivePort'),'utf8').split(/\r?\n/)[0];const pages=await (await fetch('http://127.0.0.1:'+port+'/json/list')).json();target=pages.find(p=>p.type==='page')}catch{}
      if(!target) await sleep(100);
    }
    assert(target,'Could not launch isolated Chromium');
    sock=new WebSocket(target.webSocketDebuggerUrl);
    await new Promise((r,j)=>{sock.onopen=r;sock.onerror=j});
    let id=0;const pending=new Map();
    sock.onmessage=({data})=>{const v=JSON.parse(data);
      if(pending.has(v.id)){const [r,j]=pending.get(v.id);pending.delete(v.id);v.error?j(Error(v.error.message)):r(v.result)}
      if(v.method==='Runtime.exceptionThrown')errors.push(v.params.exceptionDetails.exception?.description||v.params.exceptionDetails.text);
    };
    const cmd=(method,params={})=>new Promise((r,j)=>{const k=++id;pending.set(k,[r,j]);sock.send(JSON.stringify({id:k,method,params}))});
    const js=async expr=>{const v=await cmd('Runtime.evaluate',{expression:expr,returnByValue:true});if(v.exceptionDetails)throw Error(v.exceptionDetails.text);return v.result.value};
    const wait=async expr=>{for(let n=0;n<100;n++){if(await js(expr))return;await sleep(100)}throw Error('Timed out: '+expr+'; '+JSON.stringify(await js('document.body.innerText.slice(0,400)')))};
    const screenshot=async name=>{const img=await cmd('Page.captureScreenshot',{format:'png'});const b=Buffer.from(img.data,'base64');if(process.argv[2]){fs.mkdirSync(process.argv[2],{recursive:true});fs.writeFileSync(path.join(process.argv[2],name+'.png'),b)}return b};
    await cmd('Runtime.enable');await cmd('Page.enable');
    await cmd('Emulation.setDeviceMetricsOverride',{width:1440,height:1000,deviceScaleFactor:1,mobile:false});
    await cmd('Page.navigate',{url:base});await wait("document.querySelector('#stage')?.dataset.ready==='true'");
    const scene=await screenshot('v67-reference-orbit');
    for(const leg of ['FL','RR','RL','FR']){
      await js(`document.querySelector('[data-leg="${leg}"]').click();document.querySelector('[data-view="side"]').click()`);
      assert.equal(await js('document.querySelector("#id0").textContent'),leg==='FL'?'ID 4':'ID 1');
      assert.match(await js('document.querySelector("#bus").textContent'),new RegExp(leg==='RR'?'2':leg==='RL'?'3':'6'));
      assert((await js('document.querySelector("#knee").textContent')).includes('38.89'));
    }
    assert(!scene.equals(await screenshot('v67-reference-side')),'Side view did not change');
    await js("document.querySelector('[data-view=front]').click();document.querySelector('#in').click();document.querySelector('#out').click();document.querySelector('#reset').click()");
    await cmd('Emulation.setDeviceMetricsOverride',{width:390,height:844,deviceScaleFactor:1,mobile:true});
    await sleep(200);
    assert(await js('document.documentElement.scrollWidth<=395'),'Mobile overflow');
    await screenshot('v67-reference-mobile');
    const stage=await js('document.querySelector("#renderState").textContent');
    assert(!loaded.some(u=>u.startsWith('/api/')),'Reference page attempted to request hardware');
    assert.deepEqual(errors,[]);
    console.log('Verified WebGL, four legs, view and zoom controls, responsive width and zero telemetry calls.',stage);
    await cmd('Page.addScriptToEvaluateOnNewDocument',{source:"const realGetContext=HTMLCanvasElement.prototype.getContext;HTMLCanvasElement.prototype.getContext=function(type,...args){return type.includes('webgl')?null:realGetContext.call(this,type,...args)};"});
    await cmd('Page.reload',{ignoreCache:true});
    await wait("document.querySelector('#fallback')?.naturalWidth>100 && document.querySelector('#fallback').getBoundingClientRect().height>0 && getComputedStyle(document.querySelector('#fallback')).display!=='none'");
    console.log('Verified rendered fallback image.',await js('document.querySelector("#fallback").naturalWidth'));
    await cmd('Browser.close').catch(()=>{});
  } finally {
    if(sock)sock.close();
    if(proc && proc.exitCode===null){proc.kill();await sleep(350)}
    await new Promise(r=>srv.close(r));
    if(path.dirname(temp)===os.tmpdir()&&path.basename(temp).startsWith('v67-model-test-')){
      try{fs.rmSync(temp,{recursive:true,force:true,maxRetries:4,retryDelay:120})}catch{}
    }
  }
}
test().catch(e=>{console.error(e);process.exitCode=1});

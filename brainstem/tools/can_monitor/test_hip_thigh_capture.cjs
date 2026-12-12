// Exercise the shipped handlers on in-memory telemetry only. No network or motor interfaces.
const assert=require('node:assert/strict'),fs=require('node:fs'),path=require('node:path'),vm=require('node:vm');
const html=fs.readFileSync(path.join(__dirname,'index.html'),'utf8');
const script=html.match(/<script>([\s\S]*?)<\/script>/)[1];
const nodes=new Map();
function el(id){if(!nodes.has(id))nodes.set(id,{});return nodes.get(id)}
el('pairLeg').value='FR';el('foldLeg').value='FR';
let now=15000,seq=100;
const cx=vm.createContext({document:{hidden:false,getElementById:el},performance:{now:()=>now},setTimeout,clearTimeout,AbortController});
const run=code=>vm.runInContext(code,cx);
run(script.slice(0,script.indexOf('initCal();setInterval')));run('initCal();initFold();initPairs()');
const json=expr=>JSON.parse(run('JSON.stringify('+expr+')'));
const layout=json('calLayout'), legs=['FR','FL','RR','RL'],report=()=>json('pairReport()');
const samples=leg=>report().legs[leg].samples;
const press=()=>el('pairCapture').onclick(),ready=()=>!el('pairCapture').disabled;
function choose(leg){el('pairLeg').value=leg;el('pairLeg').onchange()}
function packet(mutate=()=>{}){
 now+=250;seq+=layout.length;
 const s={ttl_ms:1000,joints:layout.map((j,i)=>({...j,frame_seq:seq+i,state:'online',age_ms:i%3+10,raw_rad:(i+1)*4.25}))};
 mutate(s);cx.s=s;run('acceptCal(s,performance.now())');
}
const hold=(mutate)=>{for(let n=0;n<5;n++)packet(mutate)};
const row=(s,leg,k)=>s.joints.find(r=>r.leg===leg&&r.joint===k);
assert.equal(report().hardware_zero_written,false);
assert.equal(report().installation_sign,null);assert.equal(report().model_offset_rad,null);
assert.match(html,/href="#hip-thigh-calibration"/);
assert.equal((el('pairRows').innerHTML.match(/<tr>/g)||[]).length,8);
assert(el('pairExport').disabled);press();assert.equal(samples('FR').length,0);
hold();assert(ready());assert(legs.every(l=>!samples(l).length)); // no automatic recording

hold(s=>row(s,'FR','thigh').age_ms=225);press();assert(!ready());assert.equal(samples('FR').length,0);
hold(s=>row(s,'FR','thigh').state='stale');press();assert(!ready());
let frozen;
hold(s=>{const v=row(s,'FR','thigh');frozen??=v.frame_seq;v.frame_seq=frozen});press();assert(!ready());
hold(s=>row(s,'FR','thigh').raw_rad+=(seq/12%2<1?1:0));assert(!ready());
hold(s=>row(s,'FR','hip').id=4);assert(!ready()); // same bus, wrong motor
hold();now+=500;run('paintCal()');press();assert(!ready());assert.equal(samples('FR').length,0);
hold();cx.document.hidden=true;press();assert.equal(samples('FR').length,0);cx.document.hidden=false;
run("clearCal('waiting')");press();assert(!ready());packet();assert(!ready());
hold();press();press();assert(!ready());assert.equal(samples('FR').length,1);
const first=samples('FR')[0];
assert.equal(first.hip.raw_rad,4.25);assert.equal(first.thigh.raw_rad,8.5); // multi-turn, unwrapped
assert.equal(first.hip.raw_deg,4.25*180/Math.PI);assert(first.operator_confirmed);
assert(!isNaN(Date.parse(first.captured_at)));assert.equal(first.frames.length,4);
for(const f of first.frames)assert(f.estimated_skew_ms<=120);
for(const k of ['hip','thigh']){
 assert.equal(new Set(first.frames.map(f=>f[k].frame_seq)).size,4);
 assert(first[k].estimated_age_ms_at_capture<=450);
}
assert(!el('pairExport').disabled);assert.match(el('pairProgress').textContent,/1 \/ 4 条腿 · 2 \/ 8/);
assert.equal(samples('FL').length,0);choose('FL');press();assert.equal(samples('FL').length,1);
choose('FR');assert(!ready());assert(!el('pairRedo').disabled);el('pairRedo').onclick();press();assert.equal(samples('FR').length,1);
choose('RL');choose('FR');assert(!ready()); // switching legs cancels an unfinished revision
el('pairRedo').onclick();hold(s=>row(s,'FR','hip').raw_rad=4.255);press();
assert.deepEqual(samples('FR')[0],first);assert.equal(samples('FR')[1].revision,2);assert.equal(samples('FR')[1].hip.raw_rad,4.255);
for(const l of ['RR','RL']){choose(l);press();assert.equal(samples(l).length,1)}
const final=report();
assert.deepEqual(legs.map(l=>{const f=final.legs[l].samples[0];return [f.hip.port,f.hip.motor_id,f.thigh.motor_id]}),
 [['CAN 6',1,2],['CAN 6',4,5],['CAN 2',1,2],['CAN 3',1,2]]);
assert(json('foldReport()').legs.every(l=>l.groups.length===0)); // calf records independent
assert.match(el('pairProgress').textContent,/4 \/ 4 条腿 · 8 \/ 8/);
run("clearCal('lost')");assert.deepEqual(report().legs,final.legs);
assert.equal((script.match(/fetch\('\/api\/calibration'/g)||[]).length,1);
assert.doesNotMatch(script,/method\s*:\s*['"](?:POST|PUT|PATCH|DELETE)/i);
console.log('PASS: manual paired capture, 8 joint bindings, validity, freshness, skew, stability, partial export, preserved revisions and calf isolation');

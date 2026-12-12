// Offline test using the monitoring page's actual read-only frame and button handlers.
const vm=require('node:vm'),fs=require('node:fs'),path=require('node:path'),assert=require('node:assert/strict');
const html=fs.readFileSync(path.join(__dirname,'index.html'),'utf8');
const script=html.match(/<script>([\s\S]*?)<\/script>/)[1];
let time=1000,seq=0;const elems=new Map();
function el(id){if(!elems.has(id))elems.set(id,{});return elems.get(id)}
el('foldLeg').value='FR';
const cx=vm.createContext({document:{hidden:false,getElementById:el},performance:{now:()=>time},setTimeout,clearTimeout,AbortController});
const run=s=>vm.runInContext(s,cx);
run(script.slice(0,script.indexOf('initCal();setInterval')));run('initCal();initFold()');
const layout=JSON.parse(run('JSON.stringify(calLayout)')), report=()=>JSON.parse(run('JSON.stringify(foldReport())'));
function packet(rad,opts={}){
 time+=opts.dt??250;if(!opts.same)seq++;
 cx.d={ttl_ms:1000,joints:layout.map(j=>({...j,frame_seq:seq,age_ms:opts.age??5,state:'online',raw_rad:j.leg==='FR'?rad:rad+1}))};
 run('acceptCal(d,performance.now())')
}
const capture=()=>el('foldCapture').onclick();
const count=()=>report().legs[0].groups.reduce((n,g)=>n+g.records.length,0);
const hold=(v)=>{for(let n=0;n<5;n++)packet(v)};
assert.match(html,/id="fold-calibration"/);assert.match(html,/轻靠/);
assert(report().legs.every(l=>l.groups.length===0));capture();assert.equal(count(),0);
packet(7.5);for(let n=0;n<5;n++)packet(7.5,{same:true});capture();assert.equal(count(),0);
hold(7.5);assert(!el('foldCapture').disabled);assert.equal(count(),0); // stable does not record anything
capture();assert.equal(count(),1);assert(el('foldCapture').disabled);
hold(7.5);capture();assert.equal(count(),1);  // different frames; no independent motion
hold(7.63);capture();assert.equal(count(),1);  // departure alone is insufficient
hold(7.503);capture();assert.equal(count(),2);
hold(7.63);hold(7.506);capture();
let g=report().legs[0].groups[0];assert(g.min_repetitions_reached);assert(Math.abs(g.repeat_range_rad-.006)<1e-9);
assert(g.records.every(r=>r.frame_seq.length===4&&r.window_ms>=600&&r.operator_confirmed&&r.raw_rad>2*Math.PI));
assert(report().legs.slice(1).every(l=>!l.groups.length)); // duplicate motor ID 3 is isolated
const bindings=report().legs.map(j=>[j.leg,j.port,j.id]);assert.deepEqual(bindings,[['FR','CAN 6',3],['FL','CAN 6',6],['RR','CAN 2',3],['RL','CAN 3',3]]);
time+=1100;run('paintCal()');assert.equal(report().legs[0].groups[0].ended_reason,'data_gap');
packet(7.5,{age:1010});capture();assert.equal(count(),3);assert(el('foldCapture').disabled);
hold(7.5);capture();assert.equal(count(),4);assert.equal(report().legs[0].groups.length,2);
packet(7.5-2*Math.PI);assert.equal(report().legs[0].groups[1].ended_reason,'data_discontinuity');
hold(1.2);capture();seq=0;packet(1.2);assert.equal(report().legs[0].groups[2].ended_reason,'data_discontinuity');
assert.equal(report().model_knee_angle_rad,null);assert.equal(report().model_offset_rad,null);assert.equal(report().installation_sign,null);
assert.doesNotMatch(script,/method\s*:\s*['"](?:POST|PUT|PATCH|DELETE)/i);
assert.equal((script.match(/fetch\('\/api\/calibration'/g)||[]).length,1);
console.log('PASS: explicit clicks only, fresh stable window, release/return, 3 independent contacts, leg identity, expiry/jump/restart segmentation and raw-only export');

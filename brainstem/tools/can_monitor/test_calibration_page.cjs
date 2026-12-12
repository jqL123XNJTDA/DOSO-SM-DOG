// Run with "node test_calibration_page.cjs". Tests do not open network sockets.
const {readFileSync}=require('node:fs');
const {join}=require('node:path');
const vm=require('node:vm'), assert=require('node:assert/strict');
const html=readFileSync(join(__dirname,'index.html'),'utf8'), js=html.match(/<script>([\s\S]*?)<\/script>/)[1];
const elements=new Map();let clock=1000;
const element=id=>{if(!elements.has(id))elements.set(id,{});return elements.get(id)};
const cx=vm.createContext({document:{hidden:true,getElementById:element},performance:{now:()=>clock},setTimeout,clearTimeout,AbortController});
vm.runInContext(js.slice(0,js.indexOf('initCal();setInterval')),cx);
const run=src=>vm.runInContext(src,cx);
run('initCal(); clearCal("waiting")');
const model=Array.from(run('calLayout'),j=>({...j}));
assert.equal(model.length,12);
assert.deepEqual(model.map(j=>[j.leg,j.port,j.id]),Object.entries({FR:['CAN 6',1],FL:['CAN 6',4],RR:['CAN 2',1],RL:['CAN 3',1]}).flatMap(([l,[p,n]])=>[0,1,2].map(i=>[l,p,n+i])));
const make=()=>({ttl_ms:1000,joints:model.map((j,i)=>({...j,frame_seq:i+4,raw_rad:-9.7+i,state:'online',age_ms:10})).reverse()});
function update(data){cx.data=data;run('acceptCal(data,performance.now())')}
const field=t=>element('cal-FR-hip-'+t);
let data=make();
update(data);assert.equal(field('rad').textContent,'-9.7000');
assert.equal(field('deg').textContent,(-9.7*180/Math.PI).toFixed(2));
field('ref').onclick();assert.equal(field('delta').textContent,'0.00');
const first=data.joints.find(j=>j.key==='FR-hip');first.raw_rad+=.1;first.frame_seq++;clock+=50;update(data);assert.equal(field('delta').textContent,'5.73');
clock+=930;update(data);clock+=65;run('paintCal()');assert.equal(field('rad').textContent,'—');assert.equal(field('ref').disabled,true);
first.frame_seq++;clock+=15;update(data);assert.equal(field('rad').textContent,'-9.6000');assert.equal(field('delta').textContent,'—');
first.state='stale';update(data);assert.equal(field('rad').textContent,'—');assert.equal(element('cal-FL-hip-rad').textContent,'—'); // unchanged frame expired also
data=make();data.joints[0]={...data.joints[1]};update(data);assert.equal(element('calState').textContent,'0 / 12 个关节有新角度');
data=make();data.joints[0].port='CAN 1';update(data);assert.equal(field('age').textContent,'配置或数据不匹配');
data=make();data.joints.forEach(j=>j.raw_rad=Number.NaN);update(data);assert.equal(field('age').textContent,'配置或数据不匹配');
assert.match(js,/fetch\('\/api\/calibration',\{signal:ctl.signal,cache:'no-store'\}\)/);
assert.match(html,/主参考姿态 · 大腿水平，膝盖自然收拢/);
for(const [leg,angle,knee] of [['右前 FR','+38.89','主要向上'],['左前 FL','−38.89','主要向下'],['右后 RR','+38.89','主要向上'],['左后 RL','−38.89','主要向下']]){
 const row=html.split('<tr><th>'+leg+'</th>')[1].split('</tr>')[0];
 assert(row.includes('0 / 0 / '+angle)&&row.includes(knee));
}
assert.match(html,/<details><summary>另一个姿态/);
assert.doesNotMatch(js,/method:\s*['"](?:POST|PUT|DELETE|PATCH)|localStorage|sessionStorage/i);
console.log('PASS: wiring, raw multi-turn values, local reference, expiry, duplicates, invalid layout, read-only requests');

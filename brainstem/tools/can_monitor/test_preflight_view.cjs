'use strict';
const assert=require('node:assert/strict'), fs=require('node:fs'), path=require('node:path'),vm=require('node:vm');
const {buildPreflight:report,preflightReasonText:reasonText,commissionDetail}=require('./preflight_view.js');
// Read only numeric model configuration from Python; never run the controller.
const guard=fs.readFileSync(path.resolve(__dirname,'../v67_control/guard.py'),'utf8');
const ref=guard.match(/^REFERENCE = \(([^)]+)\)/m)[1].split(',').map(x=>Number(x.trim()));
assert.equal(ref.length,12);
assert.match(guard,/START_RADIUS_RAD = math\.radians\(8\)/);
function machine(){
  const q=ref.slice();q[2]=.41; // Recorded FR knee reference itself lies below its 0.4 rad model lower limit.
  return {state:'IDLE',active:false,commissioned:true,stop_pending:false,ready:true,reasons:[],
    live_preflight:{state:'passed',passed:true,elapsed_s:.505,required_s:.5,reason:''},telemetry:{
    enabled:Array(12).fill(false),faults:Array(12).fill(0),drive_timeout_ticks:Array(12).fill(2000),
    q_rad:q,dq_rad_s:Array(12).fill(0),joint_age_ms:Array(12).fill(15),gravity_body:[0,0,-1],imu_age_ms:2}};
}
const row=(s,key)=>report(s,40).find(x=>x.name.includes(key));
{
 const s=machine();s.commission_source='site_attestation';
 assert.match(commissionDetail(s),/操作者确认同事已完成相关测试/);
 assert.equal(row(s,'验收依据').detail,commissionDetail(s));assert.equal(row(s,'验收依据').status,'pass');
 s.commission_source='measured_record';assert.match(commissionDetail(s),/实机测量记录/);
 s.commission_source='new-or-missing-source';assert.match(commissionDetail(s),/未注明来源/);
 s.commissioned=false;s.commission_source='site_attestation';assert.equal(commissionDetail(s),'');
 assert.equal(row(s,'验收依据').status,'pending');
}
{
 const w='等待连续0.5秒启动预检', missing='板端缺少标定或实机验收记录，关节方向、外置 IMU 安装方向、急停及通信超时尚未核准';
 const s=machine();s.commissioned=false;s.ready=false;s.reasons=[missing,w,'右后大腿姿态超差'];
 const copy=JSON.stringify(s);assert.equal(reasonText(s).length,2);assert.match(reasonText(s)[0],/归档/);
 assert(reasonText(s).includes('右后大腿姿态超差'));assert.equal(JSON.stringify(s),copy);
 const fail='实机验证记录未通过：与当前标定不匹配';s.reasons=[fail,w];assert.deepEqual(reasonText(s),[fail]);
 delete s.live_preflight;assert.deepEqual(reasonText(s),[fail,w]);assert.deepEqual(reasonText(null),[]);
}
for(const age of [Infinity,NaN,-1,1000,1e6])assert(report(machine(),age).every(r=>r.status==='unknown'));
for(const x of [null,undefined,{},'IDLE'])assert(report(x,25).every(r=>r.status==='unknown'));
assert(report(machine(),120).every(x=>x.status==='pass')); // Fresh measurements at snapshot, RTT 120 ms.
{
 const s=machine();s.ready=false;s.commissioned=false;s.reasons=['等待连续0.5秒启动预检'];
 s.telemetry.q_rad[0]=.0798;s.telemetry.q_rad[7]=-.323;
 assert.equal(row(s,'验收依据').status,'pending');
 assert.equal(row(s,'驱动失能').status,'pass');
 assert.equal(row(s,'实时状态连续').status,'pass');  // No historical record, but live sampling passed.
 assert.equal(row(s,'启动许可').status,'fail');
 assert.equal(row(s,'起身姿态').status,'fail');assert.match(row(s,'起身姿态').detail,/右前髋 \+8\.5°、右后大腿 \+13\.9°/);
}
{
 const s=machine();s.state='TRIPPED';s.trip_reason='操作员一键失能';s.disable_confirmed=true;s.ready=false;
 assert.equal(row(s,'控制器待机').status,'fail');assert.equal(row(s,'驱动失能').status,'pass');
 s.disable_confirmed=false;assert.equal(row(s,'驱动失能').status,'unknown');
 s.telemetry.enabled[3]=true;assert.equal(row(s,'驱动失能').status,'fail');
}
{
 const s=machine();s.telemetry.drive_timeout_ticks[4]=0;assert.equal(row(s,'看门狗').status,'fail');
 s.telemetry.drive_timeout_ticks.fill(2000);s.reasons=['未确认有效电机通信超时，关节序号 2'];assert.equal(row(s,'看门狗').status,'fail');
 s.reasons=['尚无全部 12 台驱动的新鲜使能状态回报'];assert.equal(row(s,'驱动失能').status,'unknown');
 s.telemetry.faults[5]=2;assert.equal(row(s,'故障码').status,'fail');
}
{
 const s=machine();s.telemetry.q_rad[2]=.3828;s.telemetry.joint_age_ms[3]=101;
 assert.equal(row(s,'模型限位').status,'fail');assert.match(row(s,'模型限位').detail,/右前小腿/);
 assert.equal(row(s,'起身姿态').status,'unknown');s.telemetry.imu_age_ms=101;assert.equal(row(s,'倾角').status,'unknown');
 s.telemetry.gravity_body=[0,1,0];s.telemetry.imu_age_ms=2;assert.equal(row(s,'倾角').status,'fail');
 assert.equal(row(s,'启动许可').status,'unknown'); // Contradictory snapshot cannot yield all-pass text.
}
{
 const s=machine();delete s.live_preflight;  // Legacy response has no independent timer.
 assert.equal(row(s,'实时状态连续').status,'unknown');
 assert.equal(row(s,'启动许可').status,'pass');
 s.ready=false;s.reasons=['等待连续0.5秒启动预检'];
 assert.equal(row(s,'实时状态连续').status,'unknown');
 assert.equal(row(s,'启动许可').status,'fail');
 s.live_preflight={state:'timing',elapsed_s:.4999,required_s:.5,passed:false,reason:''};
 assert.equal(row(s,'实时状态连续').status,'pending');assert.match(row(s,'实时状态连续').detail,/已累计 0\.499 秒/);
 s.live_preflight={state:'blocked',elapsed_s:0,required_s:.5,passed:false,reason:'IMU反馈超时'};
 assert.equal(row(s,'实时状态连续').status,'fail');assert.match(row(s,'实时状态连续').detail,/IMU反馈超时/);
 s.live_preflight={state:'unknown',elapsed_s:0,required_s:.5,passed:false,reason:'等待第一帧'};
 assert.equal(row(s,'实时状态连续').status,'unknown');assert.equal(row(s,'实时状态连续').detail,'等待第一帧');
 s.live_preflight={state:'passed',elapsed_s:.499,required_s:.5,passed:true};
 assert.equal(row(s,'实时状态连续').status,'unknown');  // Inconsistent diagnostics never show pass.
 s.live_preflight={state:'passed',elapsed_s:.500,required_s:.5,passed:true};
 assert.equal(row(s,'实时状态连续').status,'pass');
 assert.equal(row(s,'启动许可').status,'fail');  // The timer cannot grant permission.
 s.ready=true;s.reasons=[];s.live_preflight.passed=false;
 assert.equal(row(s,'实时状态连续').status,'unknown');
 assert.equal(row(s,'启动许可').status,'unknown');
}
{
 const s=machine();s.telemetry.dq_rad_s[6]=-.36;
 assert.equal(row(s,'静止速度').status,'fail');assert.match(row(s,'静止速度').detail,/右后髋 -0.36/);
 s.telemetry.dq_rad_s[6]=.35;assert.equal(row(s,'静止速度').status,'pass');
 s.telemetry.dq_rad_s[4]=null;assert.equal(row(s,'静止速度').status,'unknown');
 s.telemetry.dq_rad_s=null;assert.equal(row(s,'静止速度').status,'unknown');
}
{
 const ctx={window:{}};vm.createContext(ctx);vm.runInContext(fs.readFileSync(path.join(__dirname,'preflight_view.js'),'utf8'),ctx);
 const s=machine(),before=JSON.stringify(s);assert(ctx.window.buildPreflight(s,1).every(r=>r.status==='pass'));assert.equal(JSON.stringify(s),before);
}
console.log('PASS read-only stand preflight, 12-joint reference, evidence, unavailable data, lock, age checks');

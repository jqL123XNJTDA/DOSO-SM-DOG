'use strict';
// Only reads local files. Run with node test_live_math.cjs.
const assert=require('node:assert/strict'),fs=require('node:fs'),path=require('node:path');
const api=require('./calibration_model/live_math.js');
const read=p=>JSON.parse(fs.readFileSync(path.join(__dirname,p),'utf8'));
const pack=read('../../../calibration_records/v67-12-joint-references-20261208T221536Z.json');
const meta=read('./calibration_model/model.json'), contract=read('../../../smalldog_v67/config/model_contract.json');
const rigid=read('./calibration_model/rigid_fold.json');
const close=(a,b,e=1e-9)=>assert.ok(Number.isFinite(a)&&Math.abs(a-b)<e, a+' versus '+b);
const refs=api.validateReference(pack), limits=new Map(meta.joints.map(j=>[j.name,j]));
const rows=api.bindings.map(b=>({leg:b.leg,joint:b.joint,port:b.port,spi:b.spi,id:b.id,
  state:'online',raw_rad:refs.get(b.name).raw_rad,frame_seq:12,age_ms:100}));
const snap={ttl_ms:1000,joints:rows.toReversed()}, byName=api.validateSnapshot(snap);
assert.equal(api.bindings.length,12); assert.equal(refs.size,12); assert.equal(byName.size,12);
assert.equal(contract.calf_total_ratio,2);
for(const b of api.bindings){
  const j=limits.get(b.name),r=byName.get(b.name),ref=refs.get(b.name),calf=b.joint==='calf';
  assert.equal(j.type,'revolute');assert.equal(r.port,'CAN '+pack.legs[b.leg].physical_can);
  const anchor=calf?(b.leg.endsWith('R')?1.3:-1.3):0;
  const delta={...r,raw_rad:r.raw_rad+.12};
  const base=api.estimate(b,ref,delta,{},j);close(base.rawRad,delta.raw_rad);close(base.deltaRad,.12);assert.equal(base.angleRad,null);
  assert.equal(base.reason,'sign_unknown');
  if(calf) assert.equal(api.estimate(b,ref,r,{sign:1},j).reason,'fold_unknown');
  for(const sign of [1,-1]){
    const opts={sign,foldedRad:anchor};
    close(api.estimate(b,ref,r,opts,j).angleRad,anchor);
    close(api.estimate(b,ref,delta,opts,j).angleRad,anchor+sign*.12/(calf?2:1));
  }
  const turns={...r,raw_rad:r.raw_rad+2*Math.PI};
  close(api.estimate(b,ref,turns,{sign:1,foldedRad:anchor},j).deltaRad,2*Math.PI);
  assert.equal(api.estimate(b,ref,turns,{sign:1,foldedRad:anchor},j).reason,'out_of_range');
  const cad=rigid.legs[b.leg],opt={sign:1,foldedRad:cad.model_rad,cadDisplay:true,cadAnchor:cad};
  assert.equal(api.estimate(b,ref,turns,opt,j).reason,'turn_ambiguous');
  if(calf){
    const atRef=api.estimate(b,ref,r,opt,j);close(atRef.angleRad,cad.model_rad);
    assert.equal(atRef.outsideSim,true);
    const step=b.leg.endsWith('R')?1:-1;
    const opened=api.estimate(b,ref,{...r,raw_rad:r.raw_rad+step},opt,j);
    close(opened.angleRad,cad.model_rad+step/2);assert.equal(opened.outsideSim,false);
    assert.equal(api.estimate(b,ref,{...r,raw_rad:r.raw_rad-1.5*step},opt,j).reason,'branch_unknown');
    assert.equal(api.estimate(b,ref,r,{...opt,cadDisplay:false},j).angleRad,null);
  }else if(b.joint==='hip'){
    const past={...r,raw_rad:r.raw_rad+1.32};close(api.estimate(b,ref,past,opt,j).angleRad,1.32);
    assert.equal(api.estimate(b,ref,past,opt,j).outsideSim,true);
    assert.equal(api.estimate(b,ref,past,{...opt,cadDisplay:false},j).angleRad,null);
  }
  assert.equal(api.estimate(b,ref,delta,{sign:1,foldedRad:anchor,ratio:0},j).angleRad,null);
  assert.equal(api.estimate(b,ref,delta,{sign:1,foldedRad:anchor,elapsedMs:900},j).rawRad,null);
  for(const k of [{state:'stale'},{raw_rad:null},{raw_rad:NaN},{frame_seq:null},{frame_seq:-1},{age_ms:null},{age_ms:-1},{age_ms:1000}]){
    const v={...delta,...k};assert.equal(api.frameIsFresh(v),false);assert.equal(api.estimate(b,ref,v).rawRad,null);
  }
}
for(const bad of [() => ({...snap,ttl_ms:1200}),()=>({...snap,joints:[...rows.slice(1),rows[1]]}),
  ()=>({...snap,joints:rows.map((r,i)=>i===0?{...r,spi:'spi1.0'}:r)}),
  ()=>({...snap,joints:rows.map((r,i)=>i===3?{...r,id:1}:r)})]) assert.throws(()=>api.validateSnapshot(bad()));
for(const field of ['motor_id','raw_deg','intended_model_angle_rad']){
  const broken=structuredClone(pack);broken.legs.FL.joints.thigh[field]=999;assert.throws(()=>api.validateReference(broken));
}
const fr=api.bindings[0],rr=api.bindings[6],r=byName.get(fr.name);
assert.equal(api.estimate(fr,refs.get(fr.name),byName.get(rr.name)).rawRad,null);
assert.equal(api.estimate(fr,refs.get(rr.name),r).deltaRad,null);
// quat_wxyz means world-from-sensor; test active +90 degree rotations and relative order.
const ident=[1,0,0,0],h=Math.sqrt(.5),x=[h,h,0,0],y=[h,0,h,0],z=[h,0,0,h];
const checkRotation=(a,b)=>{assert.ok(a);const ma=api.quatMatrix(a),mb=api.quatMatrix(b);ma.forEach((v,i)=>close(v,mb[i]));};
const vec=(M,p)=>[0,1,2].map(i=>M[i]*p[0]+M[4+i]*p[1]+M[8+i]*p[2]);
vec(api.quatMatrix(z),[1,0,0]).forEach((v,i)=>close(v,[0,1,0][i]));
checkRotation(api.relativeQuat(z,z),ident);
checkRotation(api.relativeQuat(z,z.map(v=>-v)),ident);
// qWorldSensorStart is Z+90, followed by X+90 in starting sensor axes (qZ*qX).
checkRotation(api.relativeQuat(z,[.5,.5,.5,.5]),x);
checkRotation(api.relativeQuat(z,[.5,.5,.5,.5],z),y);
assert.equal(api.relativeQuat(null,x),null); assert.equal(api.relativeQuat(ident,x,[0,0,0,0]),null);
const imu={state:'online',source:'board_telemetry',frame_ts:12.34,age_ms:100,sample:{quat_wxyz:z}};
checkRotation(api.snapshotImu(imu,899),z);
for(const [d,t] of [[imu,900],[{...imu,source:'other'},0],[{...imu,state:'no_data'},0],[{...imu,frame_ts:null},0],
  [{...imu,sample:{quat_wxyz:[0,0,0,0]}},0],[{...imu,sample:{quat_wxyz:[1,NaN,0,0]}},0]]) assert.equal(api.snapshotImu(d,t),null);
console.log('PASS: 12 physical identities, zero references, unknown signs/fold angles, output reduction and URDF limits, raw multiturn angles, stale rejection, relative quaternion and mounting basis');

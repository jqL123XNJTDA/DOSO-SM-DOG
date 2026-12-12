'use strict';
const assert=require('node:assert/strict');
const geom=require('./calibration_model/fold_geometry.js');
const m=require('./calibration_model/model.json');
const DEG=Math.PI/180;
const near=(a,b,eps=1e-8)=>assert.ok(Math.abs(a-b)<eps,`${a} differs from ${b}`);
for(const leg of ['FR','FL','RR','RL']){
  const side=leg.endsWith('R')?1:-1;
  const f=geom.fromModel(m,leg);
  assert.equal(f.ok,true);
  near(f.zeroDeg,21.105879214647);near(f.minDeg,44.024191019880);near(f.maxDeg,141.427016192120);
  assert.equal(f.slope,side);
  near(geom.fromOpening(m,leg,60).modelDeg,side*38.894120785353);
  // Independently transform the foot marker and the projected thigh pivot
  // in a 2-D view of the flexion plane for varying thigh and knee angles.
  const knee=m.joints.find(j=>j.name===leg.toLowerCase()+'_calf_joint');
  const foot=m.joints.find(j=>j.name===leg.toLowerCase()+'_foot_joint');
  const rot=(x,z,t)=>[x*Math.cos(t)+z*Math.sin(t),-x*Math.sin(t)+z*Math.cos(t)];
  const pad=rot(m.feet[leg].xyz[0],m.feet[leg].xyz[2],foot.rpy[1]);
  for(const q of [knee.lower,.43*side,1.2*side,1.7*side,knee.upper]){
    for(const thigh of [0,.5,-1.4]){
      const h=rot(-knee.xyz[0],-knee.xyz[2],thigh);
      const p=rot(foot.xyz[0]+pad[0],foot.xyz[2]+pad[1],knee.axis[1]*q+thigh);
      const alpha=Math.acos((h[0]*p[0]+h[1]*p[1])/(Math.hypot(...p)*Math.hypot(...h)))/DEG;
      const v=geom.fromOpening(m,leg,alpha);assert.ok(v.ok);near(v.modelRad,q);
    }
  }
  for(const v of [0,20,44,141.5,155,180]){
    const res=geom.fromOpening(m,leg,v);assert.equal(res.reason,'out_of_range');assert.equal(res.modelRad,null);
    near(res.extrapolatedDeg,side*(v-21.105879214647));
  }
  for(const v of [NaN,Infinity,null,'60',true,-.1,180.1]){
    const res=geom.fromOpening(m,leg,v);assert.equal(res.reason,'invalid_angle');assert.equal(res.modelRad,null);
  }
}
const mut=()=>JSON.parse(JSON.stringify(m));
// A single unsigned opening must never be used to select one of two branches.
let bad=mut();bad.joints.find(j=>j.name==='fr_calf_joint').lower=-1;assert.equal(geom.fromOpening(bad,'FR',45).reason,'invalid_model');
bad=mut();bad.feet.FR.xyz=[null,0,0];assert.equal(geom.fromOpening(bad,'FR',60).ok,false);
bad=mut();bad.joints.find(j=>j.name==='fr_calf_joint').xyz=[0,.1,0];assert.equal(geom.fromModel(bad,'FR').ok,false);
bad=mut();bad.feet.FR.link='fl_foot_Link';assert.equal(geom.fromModel(bad,'FR').ok,false);
assert.equal(geom.fromModel(m,'LF').ok,false);
// A deliberately tilted zero knee origin must be inverted before using KH.
bad=mut();bad.joints.find(j=>j.name==='fr_calf_joint').rpy[1]=3*DEG;
near(geom.fromModel(bad,'FR').zeroDeg,24.105879214647);
console.log('PASS: four CAD-derived H-K-F openings, thigh pose invariance, mirror signs, foot sphere offset, joint limits and ambiguous-branch rejection');

/* Read-only V67 display math. Angles are radians; quaternions are [w,x,y,z].
 * Validate the physical identity before combining a measurement with a reference.
 * This module has no hardware, storage, DOM or network access. */
(() => {
  'use strict';
  const finite = Number.isFinite;
  const legWiring = [['FR',6,'spi1.1',1],['FL',6,'spi1.1',4],['RR',2,'spi4.0',1],['RL',3,'spi4.1',1]];
  const axes = ['hip','thigh','calf'];
  const bindings = Object.freeze(legWiring.flatMap(([leg,bus,spi,first]) => axes.map((joint,i) =>
    Object.freeze({leg,joint,name:leg.toLowerCase()+'_'+joint+'_joint',port:'CAN '+bus,spi,id:first+i}))));
  const byName = new Map(bindings.map(b => [b.name,b]));
  const identityMatches = (r,b) => !!r && r.leg===b.leg && r.joint===b.joint && r.port===b.port && r.spi===b.spi && r.id===b.id;
  const ageOK = (age,elapsed) => finite(age) && age>=0 && finite(elapsed) && elapsed>=0 && age+elapsed<1000;
  const fullShape = (obj,keys) => obj && typeof obj==='object' && !Array.isArray(obj) &&
    Object.keys(obj).length===keys.length && keys.every(k=>Object.hasOwn(obj,k));

  function validateReference(data) {
    if(data?.schema!=='v67-manual-joint-observations/v1' || data.register!=='mechPos (0x7019)' ||
       !fullShape(data.legs,legWiring.map(l=>l[0]))) throw Error('参考文件格式或腿位不匹配');
    const records = new Map();
    for(const [leg,bus,spi] of legWiring) {
      const l=data.legs[leg];
      if(l?.physical_can!==bus || l.spi!==spi || !fullShape(l.joints,axes)) throw Error(leg+' 参考接线不匹配');
      for(const b of bindings.filter(b=>b.leg===leg)) {
        const r=l.joints[b.joint], calf=b.joint==='calf';
        if(r?.motor_id!==b.id || !finite(r.raw_rad) || !finite(r.raw_deg) ||
           Math.abs(r.raw_rad*180/Math.PI-r.raw_deg)>1e-6 ||
           r.reference!==(calf?'calf_lightly_folded_against_thigh':'hip_and_thigh_manual_alignment') ||
           r.intended_model_angle_rad!==(calf?null:0))
          throw Error(b.name+' 参考记录不匹配');
        records.set(b.name,Object.freeze({...r,...b}));
      }
    }
    return records;
  }
  function validateSnapshot(data) {
    if(data?.ttl_ms!==1000 || !Array.isArray(data.joints) || data.joints.length!==bindings.length)
      throw Error('遥测布局不完整');
    const rows=new Map();
    for(const r of data.joints) {
      const b = bindings.find(b=>identityMatches(r,b));
      if(!b || rows.has(b.name)) throw Error('遥测接线与参考记录不一致');
      rows.set(b.name,r);
    }
    return rows;
  }
  function frameIsFresh(row,elapsedMs=0) {
    return !!row && row.state==='online' && finite(row.raw_rad) && Number.isSafeInteger(row.frame_seq) &&
      row.frame_seq>=0 && ageOK(row.age_ms,elapsedMs);
  }
  // deltaRad is always a raw output-shaft change, with all turns preserved.
  // sign is the operator's preview assumption for this URDF joint's positive direction.
  // ratio = output-shaft rad / joint rad. The V67 model contract specifies 2 externally
  // for each calf. mechPos already represents the output shaft (no internal gearing).
  function estimate(binding,record,row,options={},limit=null) {
    const out={rawRad:null,deltaRad:null,angleRad:null,reason:'unavailable'};
    const b=byName.get(binding?.name);
    if(!b || !identityMatches(row,b) || !frameIsFresh(row,options.elapsedMs===undefined?0:options.elapsedMs)) return out;
    out.rawRad=row.raw_rad;
    if(!identityMatches(record,b) || !finite(record.raw_rad)) return {...out,reason:'reference'};
    const d=out.rawRad-record.raw_rad;
    if(!finite(d)) return {...out,reason:'invalid'};
    out.deltaRad=d;
    if(options.sign!==1 && options.sign!==-1) return {...out,reason:'sign_unknown'};
    const calf=b.joint==='calf', anchor=calf?options.foldedRad:record.intended_model_angle_rad;
    if(!finite(anchor)) return {...out,reason:calf?'fold_unknown':'reference'};
    const ratio=options.ratio===undefined?(calf?2:1):options.ratio;
    if(!finite(ratio)||ratio<=0) return {...out,reason:'invalid_ratio'};
    const q=anchor+options.sign*(d/ratio);
    if(!finite(q)) return {...out,reason:'invalid'};
    if(limit!==null){
      if(!finite(limit.lower)||!finite(limit.upper)||limit.lower>limit.upper)return {...out,reason:'out_of_range'};
      const beyond=q<limit.lower || q>limit.upper;
      if(options.cadDisplay===true){
        // Display-only extrapolation. Never unwrap an encoder or let a whole turn
        // alias to the same rendered mesh. Report uncertain angles as missing.
        if(Math.abs(d)>=2*Math.PI-1e-9 || Math.abs(d/ratio)>=Math.PI-1e-9 || Math.abs(q)>Math.PI+1e-9)
          return {...out,reason:'turn_ambiguous'};
        if(calf){
          const c=options.cadAnchor;
          if(!c || !finite(c.model_rad)||!finite(c.opening_deg))return {...out,reason:'cad_unknown'};
          const opening=c.opening_deg*Math.PI/180+(b.leg[1]==='R'?1:-1)*(q-c.model_rad);
          if(opening< -1e-8 || opening>Math.PI+1e-8)return {...out,reason:'branch_unknown'};
        }
        return {...out,angleRad:q,reason:'estimate',outsideSim:beyond};
      }
      if(anchor<limit.lower || anchor>limit.upper || beyond)return {...out,reason:'out_of_range'};
    }
    return {...out,angleRad:q,reason:'estimate'};
  }
  function normalizeQuat(q) {
    if(!Array.isArray(q)||q.length!==4||!q.every(finite)) return null;
    const n=Math.hypot(...q);
    if(!finite(n) || n<0.9 || n>1.1) return null;
    return q.map(v=>v/n);
  }
  function qmul(a,b) {
    const [w,x,y,z]=a,[t,i,j,k]=b;
    return [w*t-x*i-y*j-z*k,w*i+x*t+y*k-z*j,w*j-x*k+y*t+z*i,w*k+x*j-y*i+z*t];
  }
  const conjugate=([w,x,y,z])=>[w,-x,-y,-z];
  function snapshotImu(data,elapsedMs=0) {
    if(data?.state!=='online' || data.source!=='board_telemetry' || !finite(data.frame_ts) ||
       data.frame_ts<=0 || !ageOK(data.age_ms,elapsedMs)) return null;
    return normalizeQuat(data.sample?.quat_wxyz);
  }
  // q0 and q rotate sensor axes into the IMU world. M rotates sensor axes into body axes.
  // Evaluate R_B0_B = M * (R_W_S0^-1 * R_W_S) * M^-1, with identity as the aligned-mount hypothesis.
  function relativeQuat(q0,q,mount=null) {
    const a=normalizeQuat(q0),b=normalizeQuat(q),m=normalizeQuat(mount===null?[1,0,0,0]:mount);
    if(!a || !b || !m) return null;
    return normalizeQuat(qmul(qmul(m,qmul(conjugate(a),b)),conjugate(m)));
  }
  function quatMatrix(q) {
    const unit=normalizeQuat(q);
    if(!unit) return null;
    const [w,x,y,z]=unit;
    return [1-2*(y*y+z*z),2*(x*y+w*z),2*(x*z-w*y),0,
            2*(x*y-w*z),1-2*(x*x+z*z),2*(y*z+w*x),0,
            2*(x*z+w*y),2*(y*z-w*x),1-2*(x*x+y*y),0,0,0,0,1];
  }
  const api=Object.freeze({bindings,validateReference,validateSnapshot,frameIsFresh,estimate,
    snapshotImu,normalizeQuat,relativeQuat,quatMatrix});
  if(typeof module==='object' && module.exports) module.exports=api;
  else globalThis.LivePoseMath=api;
})();

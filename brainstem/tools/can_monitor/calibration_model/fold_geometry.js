/* V67 knee anchor from an orthographic side view. Input is the interior
 * angle H–K–F: H thigh flexion pivot, K knee pivot, F foot-contact sphere
 * center, all projected onto the plane normal to the knee hinge. */
(() => {
  'use strict';
  const RAD = Math.PI / 180, EPS = 1e-12;
  const fail = (reason,extra={}) => ({...extra,ok:false,reason,modelRad:null,modelDeg:null});
  const valid3 = a => Array.isArray(a) && a.length===3 && a.every(Number.isFinite);
  const dot = (a,b) => a[0]*b[0]+a[1]*b[1]+a[2]*b[2];
  const cross = (a,b) => [a[1]*b[2]-a[2]*b[1],a[2]*b[0]-a[0]*b[2],a[0]*b[1]-a[1]*b[0]];
  const project = (v,n) => {const d=dot(v,n);return v.map((x,i)=>x-d*n[i]);};
  const unit = v => {const n=Math.hypot(...v);return n>EPS?v.map(x=>x/n):null;};
  function rotateRPY(v,rpy,inverse=false) {
    // URDF uses the extrinsic rotation Rz(yaw)*Ry(pitch)*Rx(roll).
    const rotate=(a,b,ang)=>[a*Math.cos(ang)-b*Math.sin(ang),a*Math.sin(ang)+b*Math.cos(ang)];
    let [x,y,z]=v;const [r,p,h]=rpy;
    if(inverse){[x,y]=rotate(x,y,-h);[z,x]=rotate(z,x,-p);[y,z]=rotate(y,z,-r);}
    else{[y,z]=rotate(y,z,r);[z,x]=rotate(z,x,p);[x,y]=rotate(x,y,h);}
    return [x,y,z];
  }
  const opening = theta => Math.atan2(Math.abs(Math.sin(theta)),Math.cos(theta));
  function fromModel(meta,leg) {
    if(!['FR','FL','RR','RL'].includes(leg) || meta?.units!=='m' || !Array.isArray(meta.joints))
      return fail('invalid_model');
    const prefix=leg.toLowerCase()+'_';
    const find=tag=>meta.joints.find(j=>j?.name===prefix+tag+'_joint');
    const thigh=find('thigh'),knee=find('calf'),foot=find('foot'),marker=meta.feet?.[leg];
    if(!thigh || thigh.type!=='revolute' || knee?.type!=='revolute' || foot?.type!=='fixed' ||
       thigh.child!==knee.parent || knee.child!==foot.parent || foot.child!==marker?.link ||
       ![knee.xyz,knee.rpy,knee.axis,foot.xyz,foot.rpy,marker?.xyz].every(valid3) ||
       !Number.isFinite(knee.lower) || !Number.isFinite(knee.upper) || knee.lower>=knee.upper ||
       !Number.isFinite(marker.radius) || marker.radius<=0) return fail('invalid_model');
    const n=unit(knee.axis);if(!n)return fail('invalid_model');
    // H is the origin of the thigh link. Work in the zero-angle knee frame.
    const kh=unit(project(rotateRPY(knee.xyz.map(x=>-x),knee.rpy,true),n));
    const kf=unit(project(rotateRPY(marker.xyz,foot.rpy).map((x,i)=>x+foot.xyz[i]),n));
    if(!kh || !kf)return fail('invalid_model');
    const theta0=Math.atan2(dot(n,cross(kh,kf)),dot(kh,kf));
    const a=theta0+knee.lower,b=theta0+knee.upper;
    // Interior angles cannot distinguish opposite sides of a straight line.
    // Refuse a changed model whose allowed motion would cross that ambiguity.
    if(Math.ceil((a+EPS)/Math.PI)<=Math.floor((b-EPS)/Math.PI))return fail('invalid_model');
    const lowOpening=opening(a),highOpening=opening(b),slope=Math.sign(highOpening-lowOpening);
    if(!slope || Math.abs(Math.abs(highOpening-lowOpening)-(knee.upper-knee.lower))>1e-8)
      return fail('invalid_model');
    return {ok:true,reason:'ok',zeroDeg:opening(theta0)/RAD,
      minDeg:Math.min(lowOpening,highOpening)/RAD,maxDeg:Math.max(lowOpening,highOpening)/RAD,
      lower:knee.lower,upper:knee.upper,openingAtLower:lowOpening,slope};
  }
  function fromOpening(meta,leg,alphaDeg) {
    const geo=fromModel(meta,leg);
    if(!geo.ok)return geo;
    if(!Number.isFinite(alphaDeg)||alphaDeg<0||alphaDeg>180)return fail('invalid_angle',geo);
    const q=geo.lower+geo.slope*(alphaDeg*RAD-geo.openingAtLower);
    if(q<geo.lower-EPS || q>geo.upper+EPS)return fail('out_of_range',{...geo,extrapolatedDeg:q/RAD});
    // Only remove numerical roundoff at the endpoints (never clip a measurement).
    const modelRad=Math.max(geo.lower,Math.min(geo.upper,q));
    return {...geo,ok:true,reason:'ok',modelRad,modelDeg:modelRad/RAD};
  }
  const api=Object.freeze({fromModel,fromOpening});
  if(typeof module==='object' && module.exports)module.exports=api;else globalThis.V67FoldGeometry=api;
})();

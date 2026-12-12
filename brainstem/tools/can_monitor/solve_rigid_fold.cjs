// Node>=18, no dependencies. Run from any directory. --test runs primitive checks.
// Continuous one-DOF sweep of original visual STL faces, expressed about the knee.
// At an angular interval midpoint, a vertex of radius R can move no farther than
// 2R sin(width/4) to any instant in the interval. A separating-axis projection gap
// greater than that (along a unit axis) certifies the triangle pair stays disjoint.
// Recursively split intervals not so certified; keep the earliest unresolved bound
// and a separate static triangle intersection inside the final uncertainty band.
'use strict';
const fs=require('node:fs'),path=require('node:path'),crypto=require('node:crypto');
const assert=require('node:assert/strict');
const md=path.join(__dirname,'calibration_model'),root=path.resolve(__dirname,'../../..'),
  model=JSON.parse(fs.readFileSync(path.join(md,'model.json'))),rad=Math.PI/180;
const hash=b=>crypto.createHash('sha256').update(b).digest('hex');
const zero=a=>a.every(n=>n===0);
const add=(p,q)=>[p[0]+q[0],p[1]+q[1],p[2]+q[2]];
const sub=(p,q)=>[p[0]-q[0],p[1]-q[1],p[2]-q[2]];
const scale=(p,s)=>[p[0]*s,p[1]*s,p[2]*s];
const dot=(p,q)=>p[0]*q[0]+p[1]*q[1]+p[2]*q[2];
const cross=(p,q)=>[p[1]*q[2]-p[2]*q[1],p[2]*q[0]-p[0]*q[2],p[0]*q[1]-p[1]*q[0]];
const ry=(p,c,s)=>[c*p[0]+s*p[2],p[1],-s*p[0]+c*p[2]];
const norm=p=>Math.sqrt(dot(p,p));
const EPS=1e-11; // metres. Far smaller than visual mesh manufacturing uncertainty.
function bounds(points){return [0,1,2].map(k=>Math.min(...points.map(p=>p[k]))).concat([0,1,2].map(k=>Math.max(...points.map(p=>p[k]))));}
function overlap(a,b,t){return a[0]-b[3]<=t&&a[1]-b[4]<=t&&a[2]-b[5]<=t&&b[0]-a[3]<=t&&b[1]-a[4]<=t&&b[2]-a[5]<=t;}
function tri(p){
 const e=[sub(p[1],p[0]),sub(p[2],p[1]),sub(p[0],p[2])],n=cross(e[0],e[1]);
 return {p,e,n,b:bounds(p),r:Math.max(...p.map(v=>Math.hypot(v[0],v[2])))};
}
function separated(a,b,axis,tol){
 const s0=dot(a.p[0],axis),s1=dot(a.p[1],axis),s2=dot(a.p[2],axis);
 const t0=dot(b.p[0],axis),t1=dot(b.p[1],axis),t2=dot(b.p[2],axis);
 const gap=Math.max(Math.min(s0,s1,s2)-Math.max(t0,t1,t2),Math.min(t0,t1,t2)-Math.max(s0,s1,s2));
 return gap>0&&gap*gap>tol*tol*dot(axis,axis);
}
function possible(a,b,tol){
 if(!overlap(a.b,b.b,tol)||separated(a,b,a.n,tol)||separated(a,b,b.n,tol))return false;
 for(const u of a.e)for(const v of b.e)if(separated(a,b,cross(u,v),tol))return false;
 // In-plane separating axes also cover coplanar triangles. Extra axes are always
 // safe for the lower bound, including when the triangles are not coplanar.
 for(const t of [a,b])for(const e of t.e)if(separated(a,b,cross(t.n,e),tol))return false;
 return true;
}
function bvh(faces){
 const b=[Infinity,Infinity,Infinity,-Infinity,-Infinity,-Infinity];
 for(const t of faces)for(let k=0;k<3;k++){b[k]=Math.min(b[k],t.b[k]);b[k+3]=Math.max(b[k+3],t.b[k+3]);}
 if(faces.length<=12)return {b,faces};
 let k=0;for(let i=1;i<3;i++)if(b[i+3]-b[i]>b[k+3]-b[k])k=i;
 faces.sort((a,b)=>a.b[k]+a.b[k+3]-b.b[k]-b.b[k+3]);
 const mid=Math.floor(faces.length/2);return {b,left:bvh(faces.slice(0,mid)),right:bvh(faces.slice(mid))};
}
function visit(a,node,tol){
 if(!overlap(a.b,node.b,tol))return null;
 if(node.faces)return node.faces.find(t=>possible(a,t,tol))||null;
 return visit(a,node.left,tol)||visit(a,node.right,tol);
}
function load(link,xf){
 const visuals=model.links.find(l=>l.name===link).visuals;assert.equal(visuals.length,1);
 const v=visuals[0],m=model.meshes[v.mesh];
 assert(zero(v.xyz)&&zero(v.rpy)&&v.scale.every(n=>n===1)&&m.sourceScale.every(n=>n===1));
 const b=fs.readFileSync(path.join(root,'smalldog_v67',m.source)),n=b.readUInt32LE(80);
 assert.equal(hash(b),m.sourceSha256);assert.equal(b.length,84+n*50);
 const arr=[];for(let i=0;i<n;i++){
  const p=[];for(let j=0;j<3;j++){const a=96+50*i+12*j;p.push(xf([b.readFloatLE(a),b.readFloatLE(a+4),b.readFloatLE(a+8)]));}
  arr.push(p);
 }return arr;
}
// Cut only the animated calf's proximal joint region. The foot remains whole;
// no artificial end cap is created. See the 25 / 35 / 45 mm sensitivity run.
function distal(p,cut){
 const out=[];let last=p[p.length-1];
 for(const v of p){
  if((last[0]>=cut)!==(v[0]>=cut))out.push(add(last,scale(sub(v,last),(cut-last[0])/(v[0]-last[0]))));
  if(v[0]>=cut)out.push(v);last=v;
 }return out.slice(2).map((v,i)=>[out[0],out[i+1],v]);
}
function segmentTriangle(a,b,face){
 const u=sub(face.p[1],face.p[0]),v=sub(face.p[2],face.p[0]),dir=sub(b,a),h=cross(dir,v),det=dot(u,h);
 if(Math.abs(det)<1e-20)return null;
 const s=sub(a,face.p[0]),p=dot(s,h)/det,k=cross(s,u),q=dot(dir,k)/det,f=dot(v,k)/det;
 return p>=-1e-8&&q>=-1e-8&&p+q<=1+1e-8&&f>=-1e-8&&f<=1+1e-8?add(a,scale(dir,f)):null;
}
function sweep(surface,moving,top,downTo){
 const raw=moving.map(tri).filter(t=>norm(t.n)>1e-18);
 // Rotation about Y preserves per-face radial bound. No additional geometry samples
 // are used to certify an empty angle interval.
 function query(high,low){
  const mid=.5*(high+low),c=Math.cos(mid),s=Math.sin(mid),factor=2*Math.sin((high-low)/4);
  for(const t of raw){
   const rot=t.p.map(v=>ry(v,c,s)),tol=EPS+t.r*factor,b=bounds(rot);
   if(!overlap(b,surface.b,tol))continue;
   const a=tri(rot),bFace=visit(a,surface,tol);if(bFace)return [a,bFace];
  }return null;
 }
 assert.equal(query(top,top),null,'start configuration already intersects outside proximal mask');
 let first=null,hit=null,witness=null;
 function search(high,low){
  if(!query(high,low))return false;
  if(high-low>.0002*rad){
   const mid=(high+low)/2;
   return search(high,mid)||search(mid,low);
  }
  if(first===null)first=high;
  for(const angle of [high,(high+low)/2,low]){
   const pair=query(angle,angle);if(!pair)continue;
   // For actual output require a real edge entering the opposite face, independent of SAT tolerance.
   for(const [a,b] of [pair,[pair[1],pair[0]]])for(let i=0;i<3;i++){
    const p=segmentTriangle(a.p[i],a.p[(i+1)%3],b);
    if(p){hit=angle;witness=p;return true;}
   }
  }return false;
 }
 for(let a=top;a>downTo;){const z=Math.max(downTo,a-8*rad);if(search(a,z))break;a=z;}
 if(hit===null||first-hit>.002*rad)throw Error('Contact unresolved at requested angular uncertainty '+first+' / '+hit);
 return {clear_bound_deg:first/rad,intersection_deg:hit/rad,xyz_mm_at_intersection:witness.map(x=>x*1000)};
}
function test(){
 const a=tri([[0,0,0],[1,0,0],[0,1,0]]),b=tri([[.6,.6,0],[1,.6,0],[.6,1,0]]);
 assert(!possible(a,b,EPS));assert(possible(a,tri([[.3,.3,0],[1,.6,0],[.6,1,0]]),EPS));
 assert(!possible(a,tri(a.p.map(p=>add(p,[0,0,.1]))),.09));assert(possible(a,tri(a.p.map(p=>add(p,[0,0,.1]))),.11));
 assert(possible(a,tri([[.2,.2,-1],[.2,.2,1],[.8,.2,1]]),EPS));
 const clipped=distal([[-.1,0,0],[.1,.1,0],[.1,0,.1]],0);
 assert.equal(clipped.length,2);assert(clipped.flat().every(v=>v[0]>=0));
 // A rotating triangle traverses z=0 entirely inside one 8-degree sweep block,
 // with neither endpoint touching. Its highest vertex reaches the plane first.
 const plane=bvh([tri([[.5,-.5,0],[1.6,-.5,0],[1,1,0]])]),
   crossing=[[[1,-.1,-.02],[1,.1,.02],[1.1,0,0]]],exact=Math.atan(.02)/rad,
   bracket=sweep(plane,crossing,5*rad,-3*rad);
 assert(bracket.intersection_deg<=exact+1e-8&&bracket.clear_bound_deg>=exact-1e-8);
}
test();
if(process.argv.includes('--test')){console.log('PASS: coplanar separation, intersections, clearance, proximal clipping, and an analytically known contact missed by endpoint sampling');return;}
const cut=Number(process.env.V67_HINGE_CUT_MM||35)*.001,fig=Number.isFinite;
assert(fig(cut)&&cut>=.025&&cut<=.045);
assert.equal(hash(fs.readFileSync(path.join(root,model.source))),model.urdfSha256);
const out={schema:'v67-rigid-fold/v1',urdf_sha256:model.urdfSha256,method:'original visual STL, single knee axis, no wrap, rigid bodies; thigh vs distal calf and entire foot',hinge_mask:'calf local x below cut, sheet clipped without a cap',calf_proximal_cut_mm:cut*1000,angular_uncertainty_unit:'degrees about positive Y in zero knee frame',start:'most open simulation knee angle',contact_scope:'same-leg thigh vs calf/foot only; no chassis, cable, compressibility, load or verified mechanical stop',legs:{}};
for(const leg of ['FR','FL','RR','RL']){
 const prefix=leg.toLowerCase()+'_',j=n=>model.joints.find(j=>j.name===prefix+n+'_joint'),k=j('calf'),f=j('foot'),sg=k.axis[1];
 assert(zero(k.rpy)&&k.axis[0]===0&&k.axis[2]===0&&Math.abs(sg)===1&&f.rpy[0]===0&&f.rpy[2]===0);
 const thigh=bvh(load(k.parent,p=>sub(p,k.xyz)).map(tri).filter(t=>norm(t.n)>1e-18)),
       calf=load(k.child,p=>p).flatMap(t=>distal(t,cut)),pos=p=>add(f.xyz,ry(p,Math.cos(f.rpy[1]),Math.sin(f.rpy[1]))),
       foot=load(f.child,pos),footCenter=pos(model.feet[leg].xyz),origin= Math.atan2(-footCenter[2],footCenter[0]);
 assert.equal(k.xyz[2],0);assert(k.xyz[0]<0);const top=Math.max(sg*k.upper,sg*k.lower);
 const calfContact=sweep(thigh,calf,top,-8*rad),footContact=sweep(thigh,foot,top,-8*rad),pair=calfContact.intersection_deg>footContact.intersection_deg?'thigh-calf':'thigh-foot';
 const h=pair==='thigh-calf'?calfContact:footContact,world=.5*(h.clear_bound_deg+h.intersection_deg),q=world*sg*rad;
 out.legs[leg]={model_rad:q,opening_deg:origin/rad+world,contact_pair:pair,model_sim_lower_rad:k.lower,model_sim_upper_rad:k.upper,
  outside_sim_range:q<k.lower||q>k.upper,thigh_calf:calfContact,thigh_foot:footContact};
 console.log(leg,JSON.stringify(out.legs[leg]));
}
const result=JSON.stringify(out,null,2)+'\n';
if(process.env.V67_FOLD_OUT)fs.writeFileSync(process.env.V67_FOLD_OUT,result);
else if(cut===.035)fs.writeFileSync(path.join(md,'rigid_fold.json'),result);

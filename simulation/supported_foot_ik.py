"""MuJoCo-only test. Plan a lift with fixed foot *references* and joint PD + static load feedforward.

The dynamics have a free trunk, ordinary unilateral/frictional contact and no foot constraints.
The trajectory generator has no access to a real device or to future simulated contacts.
"""
import argparse
import json
from pathlib import Path
from supported_hold import DT, ORDER, KP, KD, joint_caps, mj, np, run, scene, setup
from supported_four_foot_fit import fit


def smooth(u):
    u=np.clip(u,0.,1.)
    return u**3*(10.-15.*u+6.*u*u)


def foot_jac(m,d,g,v):
    j=np.empty((3,m.nv))
    mj.mj_jacGeom(m,d,j,None,g)
    return j[:,v]


def plan(m,s,h,goal_z):
    d,i,_=setup(m,s,h)
    feet,qi,vi=i["feet"],i["q"],i["v"]
    orig=d.qpos[:7].copy()
    first_feet=d.geom_xpos[feet].copy()
    last_feet=first_feet.copy()
    last_feet[:,2]=m.geom_size[feet,0]
    rng=np.array([m.joint(j).range for j in ORDER])
    qlist=[]; flist=[]; worst=0.; max_balance_error=0.
    fractions=np.linspace(0.,1.,101)
    for u in fractions:
        d.qpos[2]=(1-u)*orig[2]+u*goal_z
        rot=(1-u)*orig[3:7]+u*np.array([1.,0,0,0]); d.qpos[3:7]=rot/np.linalg.norm(rot)
        targets=first_feet*(1-u)+last_feet*u
        # Starting reference can reflect the raw encoder estimate. Later targets obey URDF.
        for _ in range(15):
            mj.mj_forward(m,d)
            e=targets-d.geom_xpos[feet]
            if np.max(np.abs(e))<1e-7: break
            for l,g in enumerate(feet):
                js=slice(3*l,3*l+3)
                jac=foot_jac(m,d,g,vi[js])
                delta=np.linalg.solve(jac.T@jac+1.e-6*np.eye(3),jac.T@e[l])
                d.qpos[qi[js]]=np.clip(d.qpos[qi[js]]+np.clip(delta,-.1,.1),rng[js,0],rng[js,1])
        d.qvel[:]=0.; mj.mj_forward(m,d)
        worst=max(worst,float(np.max(np.linalg.norm(targets-d.geom_xpos[feet],axis=1))))
        com=d.subtree_com[m.body("base_link").id,:2]
        a=np.vstack([np.ones(4),d.geom_xpos[feet,:2].T])
        b=np.r_[1.,com]
        portions=np.linalg.lstsq(a,b,rcond=None)[0]
        if min(portions)<=0:raise ValueError("center of mass not supported by positive vertical foot loads")
        max_balance_error=max(max_balance_error,float(abs(a@portions-b).max()))
        ff=d.qfrc_bias[vi].copy()
        for g,load in zip(feet,portions*m.body_mass.sum()*9.81):
            ff-=foot_jac(m,d,g,vi)[2]*load
        qlist.append(d.qpos[qi].copy());flist.append(ff)
    if worst>.005: raise ValueError(f"foot reference residual {worst} m")
    return (np.asarray(qlist),np.asarray(flist),
            dict(max_foot_reference_error_m=worst,max_static_balance_residual=max_balance_error,
                 reference_height_m=goal_z,peak_static_feedforward_Nm=np.abs(flist).max(axis=0).tolist()))


def evaluate(m,s,h,goal_z,duration,output,label):
    qs,ffs,info=plan(m,s,h,goal_z)
    def command(t,q,dq):
        # Smooth preload of leg support before the lift; both stages have zero end slopes.
        u=smooth((t-1.5)/5.)*(len(qs)-1); j=min(int(u),len(qs)-2); a=u-j
        qref=qs[j]*(1-a)+qs[j+1]*a; ff=ffs[j]*(1-a)+ffs[j+1]*a
        return min(1,t/.5)*(KP*(qref-q)-KD*dq)+smooth(t/1.5)*ff
    path=output/(label+".csv")
    result=run(m,s,h,"blend_to_nominal",path,duration,torque_limits_nm=(5.,4.,8.),
               target_rad=qs[-1],ramp_s=5.,offline_joint_command=command,
               initial_limit_tolerance_rad=float(np.deg2rad(1.0)) if label=="encoder_estimate" else .001)
    result.update(plan=info,controller="1.5s support preload, then 5s foot-relative IK height lift with static load feedforward and local joint PD. No virtual anchors or box movement.")
    return result


def main():
    ap=argparse.ArgumentParser(description=__doc__)
    ap.add_argument("snapshot",type=Path);ap.add_argument("--output",type=Path,required=True)
    ap.add_argument("--base-height",type=float,default=.24)
    ap.add_argument("--duration",type=float,default=40.)
    args=ap.parse_args()
    s=json.loads(args.snapshot.read_text(encoding="utf-8"))
    h=float(s["support_height_m"]);m=scene(DT,support_box=(.2,.12,h))
    fitted,fi=fit(m,s,h)
    if fitted is None:raise RuntimeError(fi["message"])
    args.output.mkdir(exist_ok=True,parents=True)
    rep=dict(snapshot=args.snapshot.name,box_LWH_m=[.2,.12,h],fit=fi,duration_s=args.duration,
             raw_pose_note="Original measured estimate retained in physics; allow up to 1 degree of initial deviation, without changing the physical model limits. Four-foot fit is a separate hypothetical reconstruction.")
    for label,ss in [("encoder_estimate",s),("four_foot_fit",fitted)]:
        rep[label]=evaluate(m,ss,h,args.base_height,args.duration,args.output,label)
        print(label,rep[label].get("last_30s_hold"),rep[label].get("final_2s"),flush=True)
    (args.output/"foot-ik.json").write_text(json.dumps(rep,indent=2,allow_nan=False)+"\n",encoding="utf-8")


if __name__=="__main__":main()

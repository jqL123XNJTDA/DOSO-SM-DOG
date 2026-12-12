"""Offline free-base test of a V67 standing transfer over a fixed rigid box.

No hardware IO. The snapshot contains calibrated angles and gravity in body
coordinates. Absolute height, horizontal location and yaw are unobserved.
"""
import argparse
import csv
import hashlib
import json
import math
from pathlib import Path

from run import CONTRACT, ORDER, mj, np, scene

LEGS = ("fr", "fl", "rr", "rl")
DT = .001
RAMP = 4.
HARD_LIMITS_NM = (14.5, 14.5, 17.)
KP = np.tile([40., 40., 60.], 4)
KD = np.tile([.8, .8, 1.5], 4)


def joint_caps(limits=HARD_LIMITS_NM):
    """One positive, joint-side output ceiling per joint type, ordered hip, thigh, calf."""
    values=np.asarray(limits,dtype=float)
    if (values.shape!=(3,) or not np.all(np.isfinite(values)) or
            np.any(values<=0) or np.any(values>HARD_LIMITS_NM)):
        raise ValueError("expected three finite positive limits in joint N*m, at most 14.5, 14.5, 17 (hip, thigh, calf)")
    return np.tile(values,4)


def arr(snapshot, name, n):
    x = np.asarray(snapshot[name], dtype=float)
    if x.shape != (n,) or not np.isfinite(x).all():
        raise ValueError("Malformed measured " + name)
    return x


def attitude(g):
    if abs(np.linalg.norm(g) - 1.) > .025:
        raise ValueError("Expected unit gravity direction")
    g = g / np.linalg.norm(g)
    r, p = np.arctan2(-g[1], -g[2]), np.arcsin(g[0])
    cr, sr, cp, sp = np.cos(r/2), np.sin(r/2), np.cos(p/2), np.sin(p/2)
    return np.array([cp*cr, cp*sr, sp*cr, -sp*sr])   # zero yaw gauge


def ids(m):
    return dict(q=np.array([m.joint(j).qposadr[0] for j in ORDER]),
                v=np.array([m.joint(j).dofadr[0] for j in ORDER]),
                box=m.geom("support_box").id, floor=m.geom("floor").id,
                feet=[m.geom("collision_"+l+"_foot_Link_0").id for l in LEGS],
                belly=[i for i in range(m.ngeom) if m.geom(i).name.startswith(
                    ("collision_base_link_", "collision_battery"))])


def min_box_belly(m, d, ix):
    return min(mj.mj_geomDistance(m, d, ix["box"], j, 2., None) for j in ix["belly"])


def setup(m, s, box_h):
    ix=ids(m)
    d=mj.MjData(m)
    q=arr(s, "q_rad", 12)
    d.qpos[ix["q"]]=q
    d.qpos[3:7]=attitude(arr(s,"gravity_body",3))
    d.qvel[ix["v"]]=arr(s,"dq_rad_s",12)
    d.qvel[3:6]=arr(s,"gyro_rad_s",3)
    mj.mj_forward(m,d)
    soles = [d.geom_xpos[j,2]-m.geom_size[j,0] for j in ix["feet"]]
    z_floor = -min(soles)
    lo,hi = box_h-.1, box_h+.1
    def dist(z):
        d.qpos[2]=z
        mj.mj_forward(m,d)
        return min_box_belly(m,d,ix)
    if dist(lo)>0 or dist(hi)<0:
        raise ValueError("Cannot locate first chassis-to-box contact in candidate vertical interval")
    for _ in range(23):
        mid=(lo+hi)/2
        if dist(mid)<0: lo=mid
        else: hi=mid
    z_box=hi
    d.qpos[2]=max(z_box,z_floor)
    mj.mj_forward(m,d)
    ranges = np.array([m.joint(j).range for j in ORDER])
    outside = [j for j,x,(a,b) in zip(ORDER,q,ranges) if x<a-.001 or x>b+.001]
    conflicts=[]
    for c in d.contact:
        if c.dist<-.002:
            conflicts.append([m.geom(c.geom1).name,m.geom(c.geom2).name,float(c.dist)])
    info=dict(q_used_rad=q.tolist(),outside_urdf=outside,
              sole_z_relative_base_m=dict(zip(LEGS,soles)),
              initial_soles_above_ground_m=dict(zip(LEGS,np.asarray(soles)+d.qpos[2])),
              initial_belly_gap_to_box_m=min_box_belly(m,d,ix),
              initial_interpenetrations_deeper_than_2mm=conflicts,
              base_z_first_foot_m=z_floor, base_z_first_belly_on_box_m=z_box,
              placed_base_z_m=float(d.qpos[2]), orientation_wxyz=d.qpos[3:7].tolist())
    return d,ix,info


def support(m,d,ix):
    fz=np.zeros(4)
    box_normal=box_z=other_z=0.
    wrench=np.zeros(6)
    for i,c in enumerate(d.contact):
        if ix["box"] in c.geom: static=ix["box"]
        elif ix["floor"] in c.geom: static=ix["floor"]
        else: continue
        sign = 1. if c.geom1==static else -1.
        moving = c.geom2 if c.geom1==static else c.geom1
        mj.mj_contactForce(m,d,i,wrench)
        vertical=sign * float((wrench[:3] @ c.frame.reshape(3,3))[2])
        if static==ix["box"]:
            box_z+=vertical; box_normal+=wrench[0]
        elif moving in ix["feet"]:
            fz[ix["feet"].index(moving)]+=vertical
        else: other_z+=vertical
    return fz,box_z,box_normal,other_z


def run(m,s,h,mode,path,duration,torque_limits_nm=HARD_LIMITS_NM, *, ramp_s=RAMP, target_rad=None,
        offline_joint_command=None, initial_limit_tolerance_rad=.001):
    cap=joint_caps(torque_limits_nm)
    if not np.isfinite(ramp_s) or ramp_s<=0:
        raise ValueError("transition duration must be finite and positive")
    d,ix,init=setup(m,s,h)
    ranges=np.array([m.joint(j).range for j in ORDER])
    violation=float(max(0.,np.max(ranges[:,0]-d.qpos[ix["q"]]),np.max(d.qpos[ix["q"]]-ranges[:,1])))
    if not 0 <= initial_limit_tolerance_rad <= np.deg2rad(1.01):
        raise ValueError("offline initialization tolerance is limited to 1.01 degrees")
    init["max_initial_urdf_violation_rad"]=violation
    init["initial_limit_tolerance_rad"]=initial_limit_tolerance_rad
    if violation>initial_limit_tolerance_rad or init["initial_interpenetrations_deeper_than_2mm"]:
        return dict(initial=init, tested=False,reason="measured pose conflicts with collision geometry or joint ranges")
    q0=d.qpos[ix["q"]].copy()
    nominal=np.array([CONTRACT["standing_joint_angles_rad"][j] for j in ORDER])
    if target_rad is not None:
        goal=np.asarray(target_rad,dtype=float)
        ranges=np.array([m.joint(j).range for j in ORDER])
        if goal.shape!=(12,) or not np.all(np.isfinite(goal)) or np.any(goal<ranges[:,0]) or np.any(goal>ranges[:,1]):
            raise ValueError("desired stance lies outside URDF ranges")
    else:
        goal=nominal
    qgoal=q0 if mode=="hold_measured" else goal
    tau=np.zeros(12); peak=np.zeros(12); requested_peak=np.zeros(12); sat_steps=0
    sat_by_joint=np.zeros(12,dtype=int); pd_steps=0; tail_sat=tail_ticks=0
    records=[]
    weight=m.body_mass.sum()*9.81
    with path.open("w",newline="") as stream:
        writer=csv.writer(stream)
        writer.writerow(["time_s","base_x_m","base_y_m","base_z_m","qw","qx","qy","qz",
                         *ORDER,*[l+"_foot_load_N" for l in LEGS],"box_normal_N","box_up_N",
                         "other_floor_up_N","tilt_deg","base_speed_m_s","joint_peak_tau_Nm"])
        for k in range(round(duration/DT)):
            t=k*DT
            if k%5==0:
                x=np.clip(t/ramp_s,0.,1.)
                blend=x**3*(10+x*(-15+6*x)) # minimum jerk position, at rest at both endpoints
                per=KP*(q0+(qgoal-q0)*blend-d.qpos[ix["q"]])-KD*d.qvel[ix["v"]]
                # A stand-specific ceiling limits the complete joint-side PD output in both directions.
                requested=per * min(1.,t/.5)
                if offline_joint_command is not None:
                    requested=np.asarray(offline_joint_command(t,d.qpos[ix["q"]],d.qvel[ix["v"]]),dtype=float)
                    if requested.shape!=(12,) or not np.isfinite(requested).all():
                        raise ValueError("invalid offline joint torque vector")
                tau=np.clip(requested,-cap,cap)
                clipped=np.abs(requested)>cap
                sat_steps+=bool(np.any(clipped)); sat_by_joint+=clipped; pd_steps+=1
                if duration>=30 and t>=duration-30:
                    tail_sat+=bool(np.any(clipped)); tail_ticks+=1
                requested_peak=np.maximum(requested_peak,np.abs(requested))
                peak=np.maximum(peak,np.abs(tau))
            d.qfrc_applied[ix["v"]]=tau
            mj.mj_step(m,d)
            if abs(d.time-(k+1)*DT)>1e-5 or not np.isfinite(d.qpos).all():
                raise ValueError("physics diverged")
            # Evaluate final acceptance on 5ms samples. Trajectory exported at 50Hz.
            if (k+1)%5: continue
            mj.mj_forward(m,d)
            feet,box,normal,other=support(m,d,ix)
            tilt=math.degrees(math.acos(np.clip(d.body("base_link").xmat[8],-1.,1.)))
            speed=float(np.linalg.norm(d.qvel[:3]))
            row=[float(d.time),*d.qpos[:7],*d.qpos[ix["q"]],*feet,normal,box,other,tilt,speed,float(np.max(np.abs(tau)))]
            if (k+1)%20==0: writer.writerow(row)
            records.append((d.time,feet.copy(),normal,box,other,tilt,speed,d.qpos[:3].copy(), np.linalg.norm(d.qvel[3:6])))
    tail=[r for r in records if r[0]>duration-2.-DT/2]
    foot_forces=np.array([r[1] for r in tail])
    box_norm=np.array([r[2] for r in tail])
    box_z=np.array([r[3] for r in tail])
    other=np.array([r[4] for r in tail]); tilt=np.array([r[5] for r in tail]); speed=np.array([r[6] for r in tail])
    base=np.array([r[7] for r in tail])
    criteria=dict(all_four_feet_carry_at_least_3N=bool(foot_forces.min()>3.),
                  box_unloaded_below_1N=bool(box_norm.max()<1.),
                  no_other_body_floor_load_above_1N=bool(np.max(np.abs(other))<1.),
                  foot_load_accounts_for_weight=bool(np.all(np.abs(foot_forces.sum(axis=1)/weight-1.)<.05)),
                  upright_below_10deg=bool(tilt.max()<10.),base_speed_below_2cm_s=bool(speed.max()<.02),
                  base_angular_speed_below_5deg_s=bool(max(r[8] for r in tail)<np.deg2rad(5)))
    def released(r):
        return min(r[1])>3 and r[2]<1. and abs(r[4])<1.
    last_fail=max((i for i,r in enumerate(records) if not released(r)),default=-1)
    unload_s=records[last_fail+1][0] if last_fail<len(records)-1 else None
    runs=[]; first=None
    for i,r in enumerate(records):
        if released(r):
            if first is None: first=i
        elif first is not None:
            runs.append(records[i-1][0]-records[first][0]); first=None
    if first is not None:
        runs.append(records[-1][0]-records[first][0])
    window=[r for r in records if r[0]>=duration-30.-1e-9] if duration>=30. else []
    audit30=None if not window else dict(
        min_single_foot_N=float(min(min(r[1]) for r in window)),
        max_box_normal_N=float(max(r[2] for r in window)),max_other_floor_N=float(max(abs(r[4]) for r in window)),
        max_tilt_deg=float(max(r[5] for r in window)),max_base_speed_m_s=float(max(r[6] for r in window)),
        max_angular_speed_deg_s=float(np.rad2deg(max(r[8] for r in window))),
        max_relative_weight_residual=float(max(abs(sum(r[1])/weight-1.) for r in window)))
    if audit30:
        audit30["pass"]=bool(audit30["min_single_foot_N"]>3 and audit30["max_box_normal_N"]<1
             and audit30["max_other_floor_N"]<1 and audit30["max_tilt_deg"]<10 and audit30["max_base_speed_m_s"]<.02
             and audit30["max_angular_speed_deg_s"]<5 and audit30["max_relative_weight_residual"]<.05)
    return dict(tested=True, independent_hold_last_two_seconds=all(criteria.values()),
                criteria=criteria,initial=init,target_rad=qgoal.tolist(),ramp_s=ramp_s,
                four_feet_carrying_box_unloaded_continuously_since_s=unload_s,
                longest_four_feet_box_unloaded_s=max(runs,default=0.),last_30s_hold=audit30,
                final_2s=dict(avg_load_N=dict(zip(LEGS,np.mean(foot_forces,axis=0))),
                              min_foot_load_N=float(foot_forces.min()),
                              max_box_normal_N=float(box_norm.max()),mean_box_support_N=float(box_z.mean()),
                              max_other_floor_load_N=float(np.max(np.abs(other))),mean_base_z_m=float(base[:,2].mean()),
                              max_tilt_deg=float(tilt.max()),max_base_speed_m_s=float(speed.max())),
                joint_side_limits_hip_thigh_calf_Nm=cap[:3].tolist(),
                whole_trial_peak_joint_tau_Nm=peak.tolist(),before_limit_peak_joint_tau_Nm=requested_peak.tolist(),
                pd_ticks=pd_steps,capped_PD_ticks=sat_steps,capped_PD_ticks_by_joint=sat_by_joint.tolist(),
                last_30s_capped_PD_ticks=tail_sat if tail_ticks else None,
                last_30s_total_PD_ticks=tail_ticks if tail_ticks else None,
                trajectory=path.name)


def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument("snapshot",type=Path)
    p.add_argument("--output",required=True,type=Path)
    p.add_argument("--top",nargs=2,type=float,default=(.20,.12),metavar=("LENGTH_M","WIDTH_M"))
    p.add_argument("--heights",nargs="+",type=float,help="Box heights in meters. Without these, test geometric first-touch +/- 2cm.")
    p.add_argument("--duration",type=float,default=30.)
    p.add_argument("--ramp-s",type=float,default=RAMP,help="time to reach the nominal joint target in simulation")
    p.add_argument("--initial-limit-tolerance-deg",type=float,default=math.degrees(.001),
                   help="allow a small initial estimate outside the URDF for sensitivity testing only; does not alter physics limits")
    p.add_argument("--torque-limits-nm",nargs=3,type=float,default=HARD_LIMITS_NM,
                   metavar=("HIP","THIGH","CALF"),help="symmetric joint-side caps in N*m across all four legs; default 14.5 14.5 17")
    args=p.parse_args()
    if not 0<args.ramp_s<=args.duration or not 0<=args.initial_limit_tolerance_deg<=1.01:
        p.error("invalid ramp duration or initialization tolerance (maximum 1.01 degrees)")
    try: joint_caps(args.torque_limits_nm)
    except ValueError as exc: p.error(str(exc))
    if not math.isfinite(args.duration) or not 7<=args.duration<=120:
        p.error("duration must be between 7 and 120 seconds")
    s=json.loads(args.snapshot.read_text(encoding="utf-8"))
    if "order" in s and list(s["order"])!=[leg.upper()+"_"+j for leg in LEGS for j in ("hip","thigh","calf")]:
        raise ValueError("unexpected snapshot joint order")
    args.output.mkdir(parents=True,exist_ok=True)
    refm=scene(DT,support_box=(*args.top,.2))
    _,_,init=setup(refm,s,.2)
    hstar=.2+init["base_z_first_foot_m"]-init["base_z_first_belly_on_box_m"]
    heights=args.heights or [hstar-.02,hstar,hstar+.02]
    report=dict(snapshot=args.snapshot.name, snapshot_sha256=hashlib.sha256(args.snapshot.read_bytes()).hexdigest(),
                model="free-base local V67 URDF; rigid body and soles, flat floor, centered rigid stationary box; friction 0.8",
                init="Measured q/dq, tilt and gyro; assume sensor axes=body. XY centered, yaw=0, linear velocity=0. Height chosen to avoid foot/floor and body/box overlap; initialization has no virtual pose constraints.",
                controllers=f"Measured pose reference or V67 nominal standing pose in {args.ramp_s:g} s (minimum-jerk interpolation), joint PD at 200Hz. No balance policy, gravity feedforward, motion enable or robot IO.",
                box_length_width_m=list(args.top), geometric_first_touch_box_height_m=hstar,
                foot_z_relative_to_base_m=init["sole_z_relative_base_m"],box_heights_from=("given" if args.heights else "sensitivity scenarios; not a real box measurement"),
                test_duration_s=args.duration, hard_joint_limits_Nm=HARD_LIMITS_NM,
                joint_side_limits_hip_thigh_calf_Nm=args.torque_limits_nm,acceptance_tail_s=2.,weight_N=float(refm.body_mass.sum()*9.81),trials={})
    for i,h in enumerate(heights):
        m=scene(DT,support_box=(*args.top,h))
        report["trials"][str(i)]=trial={"height_m":h}
        for mode in ("hold_measured","blend_to_nominal"):
            trial[mode]=run(m,s,h,mode,args.output/f"h{i}-{mode}.csv",args.duration,
                            ramp_s=args.ramp_s,torque_limits_nm=args.torque_limits_nm,
                            initial_limit_tolerance_rad=math.radians(args.initial_limit_tolerance_deg))
    (args.output/"supported-hold.json").write_text(json.dumps(report,indent=2,allow_nan=False)+"\n",encoding="utf-8")
    for t in report["trials"].values():
        print(round(t["height_m"],4),[(k,v.get("independent_hold_last_two_seconds"),v.get("final_2s",{}).get("mean_box_support_N"),v.get("reason")) for k,v in t.items() if isinstance(v,dict)])


if __name__=="__main__":
    main()

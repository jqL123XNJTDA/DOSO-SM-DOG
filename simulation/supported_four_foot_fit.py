"""Geometric sensitivity trial on an explicitly fitted, unmeasured initial pose.

Match the field observation of four soles at floor level and torso just on
the box. The measured-angle simulation is separate and remains unchanged.
"""
import argparse
import hashlib
import json
from pathlib import Path

from scipy.optimize import minimize
from supported_hold import DT, HARD_LIMITS_NM, LEGS, ORDER, joint_caps, mj, np, run, scene, setup


def fit(m, snapshot, height):
    d, ix, initial = setup(m, snapshot, height)
    # Preserve the measured-case trunk position, orientation and whole-robot
    # center of mass. No reference for each foot's horizontal position exists.
    if initial["initial_belly_gap_to_box_m"] > 1e-5:
        return None, {"fit_ok":False, "reason":"unaltered base pose does not touch the box"}
    q0 = np.array(snapshot["q_rad"])
    bid = m.body("base_link").id
    com0 = d.subtree_com[bid].copy()
    initial_base = d.qpos[:7].copy()
    limits=np.asarray([m.joint(j).range for j in ORDER])
    max_delta=np.deg2rad(15.)
    bounds = list(zip(np.maximum(q0-max_delta,limits[:,0]),np.minimum(q0+max_delta,limits[:,1])))

    def residual(q):
        d.qpos[ix["q"]] = q
        mj.mj_forward(m,d)
        gaps = [d.geom_xpos[g,2]-m.geom_size[g,0] for g in ix["feet"]]
        return np.r_[gaps,d.subtree_com[bid]-com0]

    sol=minimize(lambda q:0.5*sum((q-q0)**2),q0,
                 jac=lambda q:q-q0,method="SLSQP",bounds=bounds,
                 constraints=[dict(type="eq",fun=residual)],options=dict(ftol=1e-12,maxiter=200))
    values = residual(sol.x)
    assert np.array_equal(initial_base,d.qpos[:7])
    corrections = np.rad2deg(sol.x-q0)
    ok = sol.success and np.max(np.abs(values))<1e-5 and np.max(np.abs(corrections))<15.
    info=dict(fit_ok=bool(ok),message=sol.message,
              status="synthetic contact-consistent pose, not another measurement; no physical zero or sign changes",
              objective="local minimum squared joint-angle change, all joints in radians with equal weights",
              hard_constraints="Only shape is varied at initialization; base_link XYZ and attitude fixed; whole-body COM XYZ unchanged; 4 foot spheres tangent to flat floor. Centered box remains fixed. No toe XY measurements supplied.",
              source_pose=q0.tolist(),fitted_q_rad=sol.x.tolist(),q_order=ORDER,
              joint_corrections_deg=dict(zip(ORDER,corrections)),max_abs_joint_correction_deg=float(np.max(np.abs(corrections))),
              foot_gaps_before_m=initial["initial_soles_above_ground_m"],
              foot_gaps_after_m=dict(zip(LEGS,values[:4])),delta_whole_body_com_m=values[4:].tolist(),
              base_xyz_quat_wxyz=d.qpos[:7].tolist())
    fitted=dict(snapshot)
    fitted["q_rad"]=sol.x.tolist()
    return (fitted if ok else None), info


def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument("snapshot",type=Path);p.add_argument("--output",required=True,type=Path)
    p.add_argument("--top",nargs=2,type=float,default=[.2,.12]);p.add_argument("--height",type=float,default=.2)
    p.add_argument("--four-feet-observed",action="store_true",help="set only if four feet were reported touching in this snapshot")
    p.add_argument("--torque-limits-nm",nargs=3,type=float,default=HARD_LIMITS_NM,
                   metavar=("HIP","THIGH","CALF"),help="symmetric joint-side limits in N*m")
    args=p.parse_args()
    try: joint_caps(args.torque_limits_nm)
    except ValueError as exc: p.error(str(exc))
    args.output.mkdir(parents=True,exist_ok=True)
    s=json.loads(args.snapshot.read_text(encoding="utf-8"))
    m=scene(DT,support_box=(*args.top,args.height))
    fitted,info=fit(m,s,args.height)
    report=dict(snapshot=args.snapshot.name,snapshot_sha256=hashlib.sha256(args.snapshot.read_bytes()).hexdigest(),
                support_height_m=args.height,
                four_feet_contact_observed=args.four_feet_observed,
                contact_assumption=("Four feet reported touching, individual loads unknown." if args.four_feet_observed else
                                    "Four soles tangent to the ground is a sensitivity condition only; no current physical contact or load measurement."),
                box_length_width_height_m=[*args.top,args.height],fit=info,duration_s=40.,
                joint_side_limits_hip_thigh_calf_Nm=args.torque_limits_nm,
                after_reset="Unconstrained floating base and 12 moving joints; tangent soles can slip or lift, no constraints from fit remain active. Same PD, orientation, velocities, limits and ramp as the original measured trial.")
    if fitted is not None:
        report["trials"]={mode:run(m,fitted,args.height,mode,args.output/f"fitted-{mode}.csv",40.,torque_limits_nm=args.torque_limits_nm)
                          for mode in ("hold_measured","blend_to_nominal")}
        report["hold_measured_label"]="In this sensitivity run 'hold_measured' means holding fitted q, not original measured q."
    (args.output/"four-foot-sensitivity.json").write_text(json.dumps(report,indent=2,allow_nan=False)+"\n",encoding="utf-8")
    print("fit",info.get("fit_ok"),"max correction",info.get("max_abs_joint_correction_deg"))
    for name,trial in report.get("trials",{}).items():
        print(name,trial.get("tested"),trial.get("last_30s_hold"),trial.get("four_feet_carrying_box_unloaded_continuously_since_s"))


if __name__=="__main__":
    main()

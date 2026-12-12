"""Offline first-step and optional Rust slow-rise closed-loop test over a support box."""
import argparse
import csv
import hashlib
import json
from pathlib import Path

from run import ROOT, ORDER, brainstem_process, mj, np, ort, scene, yaml
from supported_hold import DT, HARD_LIMITS_NM, LEGS, joint_caps, setup, support

DIR=ROOT/"brainstem/models/lope12/lope12_stand_up"
SIDE=np.array([1.,-1.,1.,-1.])


def first_step(s):
    cfg=yaml.safe_load((DIR/"policy.yaml").read_text(encoding="utf8"))
    path=DIR/cfg["model"]["file"]
    sha=hashlib.sha256(path.read_bytes()).hexdigest()
    if sha != cfg["model"]["sha256"]: raise RuntimeError("weight checksum mismatch")
    opt=ort.SessionOptions(); opt.intra_op_num_threads=1
    net=ort.InferenceSession(str(path),opt,providers=["CPUExecutionProvider"])
    base=np.array(cfg["kinematics"]["standing_pose"][:12]); decode=cfg["action_decode"]
    scale=np.tile(decode["scale_per_group"][:3],4)
    def target(q,dq,g,gyro,last):
        x=np.r_[np.clip(gyro,-400,400)*.25,g,[0]*3,q-base,np.clip(dq,-2000,2000)*.05,last]
        raw=net.run(["actions"],{"obs":np.clip(x,-100,100)[None,:].astype(np.float32)})[0][0]
        qdes=np.clip(base+scale*np.clip(raw,*decode["raw_clip"]),decode["lower_limits"][:12],decode["upper_limits"][:12])
        return raw,qdes
    gold=json.loads((DIR/"golden.json").read_bytes())
    last=np.zeros(12); err=0.
    for row in gold["steps"]:
        last,dest=target(np.array(row["q"][:12]),np.array(row["dq"][:12]),row["projected_gravity"],row["gyro_rad_s"],last)
        err=max(err, np.max(np.abs(last-row["expected_raw_action"][:12])), np.max(np.abs(dest-row["expected_decoded_target"][:12])))
    if err>gold["max_abs_tolerance"]: raise RuntimeError("ONNX/decode does not match golden sequence")
    q,dq,g=map(np.array,(s["q_rad"],s["dq_rad_s"],s["gravity_body"]))
    _,qdes=target(q,dq,g,s["gyro_rad_s"],np.zeros(12))
    raw=np.array(cfg["gains"]["kp"][:12])*(qdes-q)-np.array(cfg["gains"]["kd"][:12])*dq
    knees=q[2::3]*SIDE; kc=(knees>=.3)&(knees<.85)
    ret=dict(policy_sha256=sha,golden_max_err=float(err),
             physical_gate_checked=False,pose_window_ok=bool(all(kc) and g[2]<-.85),
             tilt_deg=float(np.rad2deg(np.arccos(np.clip(-g[2],-1,1)))),normalized_knees_deg=np.rad2deg(knees).tolist(),
             per_knee_in_window=kc.tolist(),measured_q_deg=np.rad2deg(q).tolist(),first_target_deg=np.rad2deg(qdes).tolist(),
             unconstrained_pd_joint_nm=raw.tolist(), measured_ages_ms=[*s["joint_age_ms"],s["imu_age_ms"]])
    for key,cap in (("native_package",HARD_LIMITS_NM),("sim_only_limits",(5,4,8))):
        lim=joint_caps(cap)
        ret[key]=dict(limits_hip_thigh_calf_nm=cap,first_torque_nm=np.clip(raw,-lim,lim).tolist(),
                      clipped_joints=[j for j,t,c in zip(ORDER,raw,lim) if abs(t)>c])
    return ret


def closed_loop(m,s,height,out,binary,lib):
    _,_,original=setup(m,s,height)
    q=np.array(s["q_rad"])
    limits=np.array([m.joint(n).range for n in ORDER]); qfit=np.clip(q,limits[:,0],limits[:,1])
    corrections=np.rad2deg(qfit-q)
    result=dict(raw_initial_geometry=original,initial_q_correction_deg=corrections.tolist(),
                model_adjustment="Only the simulation initial angles outside the URDF are brought to nearest bound. Snapshot, policy input limits, URDF and physical calibration unchanged.",
                backend="Actual x86_64 Brainstem Lope12 sim FSM/RS02 loop under WSL, outer MuJoCo joint torque clip 5/4/8 Nm (simulation only)")
    if max(abs(corrections))>2: return dict(result,tested=False,reason="initial correction exceeds diagnostic 2deg bound")
    fit={**s,"q_rad":qfit.tolist()}; d,ix,initial=setup(m,fit,height)
    result["initial"]=initial
    if initial["initial_interpenetrations_deeper_than_2mm"] or initial["outside_urdf"]:
        return dict(result,tested=False,reason="model collision or out-of-range even in bounded start")
    knees=qfit[2::3]*SIDE
    if not (all((.3<=knees)&(knees<.85)) and s["gravity_body"][2]<-.85):
        return dict(result,tested=False,reason="pose not eligible for native Lope12 StandUp")
    cap=joint_caps((5,4,8)); tau=np.zeros(12); peak=np.zeros(12); sat=0; lastphase=None; phases=[]; tail=[]; nctrl=0
    weight=m.body_mass.sum()*9.81; fail=None
    with (out/"slow-rise-native-loop.csv").open("w",newline="") as stream:
        w=csv.writer(stream); w.writerow(["time_s","fsm","base_z_m","tilt_deg","box_load_N",*[l+"_foot_N" for l in LEGS],"other_floor_N","max_abs_tau_nm","base_speed_m_s","angular_speed_deg_s"])
        try:
            with (out/"native-stderr.log").open("w",encoding="utf-8") as err, brainstem_process(binary,lib,stderr=err) as ctrl:
                for k in range(40000):
                    if k%5==0:
                        mj.mj_forward(m,d); local_v=np.zeros(6)
                        R=d.body("base_link").xmat.reshape(3,3)
                        mj.mj_objectVelocity(m,d,mj.mjtObj.mjOBJ_BODY,m.body("base_link").id,local_v,1)
                        sample=dict(q=d.qpos[ix["q"]].tolist(),dq=d.qvel[ix["v"]].tolist(),gravity=(-R[2]).tolist(),
                                    gyro=local_v[:3].tolist(),quat=d.qpos[3:7].tolist())
                        ctrl.stdin.write(json.dumps(sample)+"\n"); ctrl.stdin.flush()
                        line=ctrl.stdout.readline()
                        if not line: raise RuntimeError("Rust process stopped at %.3f s"%d.time)
                        packet=json.loads(line); phase=packet["phase"]; requested=np.array(packet["tau"])
                        if requested.shape!=(12,) or not np.isfinite(requested).all(): raise ValueError("invalid torque")
                        tau=np.clip(requested,-cap,cap); peak=np.maximum(peak,abs(tau))
                        nctrl+=1; sat+=bool((abs(requested)>cap).any())
                        if phase!=lastphase:
                            phases.append([float(d.time),phase]);lastphase=phase
                        f,boxn,_,other=support(m,d,ix)
                        tilt=float(np.rad2deg(np.arccos(np.clip(R[2,2],-1,1))))
                        values=[d.time,phase,d.qpos[2],tilt,boxn,*f,other,max(abs(tau)),np.linalg.norm(d.qvel[:3]),np.rad2deg(np.linalg.norm(d.qvel[3:6]))]
                        if k%20==0: w.writerow(values)
                        if d.time>10.-1.e-8: tail.append(values)
                    d.qfrc_applied[ix["v"]]=tau; mj.mj_step(m,d)
                    if abs(d.time-(k+1)*DT)>1e-5 or not np.isfinite(d.qpos).all(): raise RuntimeError("physics error")
        except (OSError, RuntimeError, ValueError) as e:
            fail=str(e)
    result.update(tested=nctrl>0,elapsed_sim_s=float(d.time),failure=fail,native_phase_changes=phases, native_stderr=(out/"native-stderr.log").read_text(encoding="utf8",errors="replace"),
                  capped_control_ticks=sat,pd_ticks=nctrl,peak_joint_torque_nm=peak.tolist(),tail_pass=False)
    if fail is None and len(tail)>=5999:
        tilt=max(r[3] for r in tail); box=max(r[4] for r in tail); f=min(min(r[5:9]) for r in tail)
        other=max(abs(r[9]) for r in tail); v=max(r[11] for r in tail); ang=max(r[12] for r in tail)
        residual=max(abs(sum(r[5:9])/weight-1) for r in tail)
        physical=tilt<10 and box<1 and f>3 and other<1 and v<.02 and ang<5 and residual<.05
        standing=all(r[1]=="Standing" for r in tail)
        result.update(tail_pass=bool(physical and standing),all_tail_fsm_standing=standing,
                      physical_criteria_pass=bool(physical),max_tilt_deg=float(tilt),max_box_N=float(box),min_single_foot_N=float(f),
                      max_nonfoot_ground_N=float(other),max_lin_speed_m_s=float(v),max_ang_speed_deg_s=float(ang),max_weight_residual=float(residual))
    return result


if __name__=="__main__":
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument("snapshot",type=Path);p.add_argument("--height",required=True,type=float);p.add_argument("--output",required=True,type=Path)
    p.add_argument("--rust");p.add_argument("--ort-lib");p.add_argument("--four-foot-fit",type=Path);a=p.parse_args()
    s=json.loads(a.snapshot.read_bytes());a.output.mkdir(parents=True,exist_ok=True)
    r=dict(snapshot=a.snapshot.name,snapshot_sha256=hashlib.sha256(a.snapshot.read_bytes()).hexdigest(),
           height_m=a.height,box_top_assumed_m=[.20,.12],joint_order=ORDER,first_step=first_step(s))
    dest=a.output/"slow-rise-policy-check.json";dest.write_text(json.dumps(r,indent=2,allow_nan=False)+"\n",encoding="utf-8")
    trial_input=s
    eligible=r["first_step"]["pose_window_ok"]
    if a.four_foot_fit:
        info=json.loads(a.four_foot_fit.read_bytes())
        if (info.get("snapshot_sha256")!=r["snapshot_sha256"] or not info["fit"]["fit_ok"] or
                info["fit"]["source_pose"]!=s["q_rad"] or info["box_length_width_height_m"]!=[.20,.12,a.height] or
                info["fit"]["q_order"]!=list(ORDER)):
            raise ValueError("fit is not from same snapshot, height and joint order")
        trial_input={**s,"q_rad":info["fit"]["fitted_q_rad"]}
        r["fit_note"]="Geometric contact sensitivity, not another motor measurement. First_step remains the actual observation."
        r["sensitivity_first_step"]=first_step(trial_input)
        eligible=r["sensitivity_first_step"]["pose_window_ok"]
    if a.rust:
        if eligible:
            r["closed_loop"]=closed_loop(scene(DT,support_box=(.20,.12,a.height)),trial_input,a.height,a.output,a.rust,a.ort_lib)
        else:
            r["closed_loop"]=dict(tested=False,reason="initial pose does not meet Lope12 StandUp geometry")
    dest.write_text(json.dumps(r,indent=2,allow_nan=False)+"\n",encoding="utf-8")
    print(dest)

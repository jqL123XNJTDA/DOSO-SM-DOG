"""Compare software torque ceilings for the supported-standing simulation only.

The full 40 s trial is rerun for each ceiling. A previously measured snapshot
and its four-foot-contact pose fit are tested independently. No hardware IO.
"""
import argparse
from concurrent.futures import ProcessPoolExecutor
from functools import lru_cache
import hashlib
import inspect
import json
from pathlib import Path

from supported_hold import DT, ORDER, np, run, scene

ROOT = Path(__file__).resolve().parents[1]
SOURCE = ROOT / "calibration_records/supported_stand/snapshot-20261209-071925.json"
FIT = ROOT / "simulation/supported/20261209-box20-fitted/four-foot-sensitivity.json"
PROFILE = {
    "hardware_envelope": (14.5, 14.5, 17.),
    "5_4_8": (5., 4., 8.),
    "5_4_7": (5., 4., 7.),
    "5_4_6": (5., 4., 6.),
    "5_4_5": (5., 4., 5.),
    "5_4_4": (5., 4., 4.),
}
DURATION = 40.
PD_HZ = 200
BOX = (.2, .12, .2)


def sha(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def load_inputs(snapshot, fit_path):
    data = json.loads(snapshot.read_bytes())
    report = json.loads(fit_path.read_bytes())
    info = report["fit"]
    if (not info["fit_ok"] or report["snapshot_sha256"] != sha(snapshot)
            or tuple(report["box_length_width_height_m"]) != BOX
            or info["q_order"] != list(ORDER)
            or info["source_pose"] != data["q_rad"]):
        raise ValueError("contact fit does not match the 20 cm box snapshot")
    return {"measured": data, "four_foot_fit": {**data, "q_rad":info["fitted_q_rad"]}}


@lru_cache(maxsize=1)
def model():
    return scene(DT, support_box=BOX)


def simulate(job):
    case, state, name, output = job
    caps=PROFILE[name]
    trial=run(model(), state, BOX[2], "blend_to_nominal", output / f"{case}-{name}.csv",
              DURATION, torque_limits_nm=caps)
    if not trial["tested"]:
        raise ValueError(f"invalid start for {case} / {name}: {trial['reason']}")
    peak=np.array(trial["whole_trial_peak_joint_tau_Nm"]).reshape(4,3).max(axis=0)
    if np.any(peak > np.asarray(caps)+1e-8):
        raise AssertionError("actual command exceeded selected torque limit")
    audit=trial["last_30s_hold"]
    sat=trial["capped_PD_ticks"]
    assert trial["pd_ticks"]==PD_HZ*DURATION
    assert tuple(trial["joint_side_limits_hip_thigh_calf_Nm"])==caps
    row={
        "pose":case, "profile":name, "hip_thigh_calf_caps_Nm":caps,
        "last_30s_independent_stance_pass":audit["pass"],
        "last_30s_max_box_load_N":audit["max_box_normal_N"],
        "last_30s_min_single_foot_load_N":audit["min_single_foot_N"],
        "last_30s_max_tilt_deg":audit["max_tilt_deg"],
        "last_2s_mean_base_height_m":trial["final_2s"]["mean_base_z_m"],
        "unloaded_through_end_since_s":trial["four_feet_carrying_box_unloaded_continuously_since_s"],
        "peak_joint_torque_by_group_Nm":peak.tolist(),
        "any_joint_saturated_time_s":sat/PD_HZ,
        "any_joint_saturated_percent":100.*sat/(PD_HZ*DURATION),
        "last_30s_any_joint_saturated_percent":100.*trial["last_30s_capped_PD_ticks"]/trial["last_30s_total_PD_ticks"],
        "per_joint_saturated_s":(np.array(trial["capped_PD_ticks_by_joint"])/PD_HZ).tolist(),
    }
    return row,trial


def write(path,obj):
    path.write_text(json.dumps(obj, indent=2, allow_nan=False)+"\n",encoding="utf-8")


def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument("--snapshot",type=Path,default=SOURCE)
    p.add_argument("--fitted-report",type=Path,default=FIT)
    p.add_argument("--output",type=Path,required=True)
    p.add_argument("--workers",type=int,choices=range(1,5),default=3)
    args=p.parse_args()
    if "torque_limits_nm" not in inspect.signature(run).parameters:
        p.error("supported_hold.run must apply torque_limits_nm in its 200 Hz PD loop")
    states=load_inputs(args.snapshot,args.fitted_report)
    args.output.mkdir(parents=True,exist_ok=True)
    jobs=[(case,state,name,args.output) for case,state in states.items() for name in PROFILE]
    rows=[]; full={}
    with ProcessPoolExecutor(max_workers=args.workers) as pool:
        for row,trial in pool.map(simulate,jobs):
            name=row["profile"]; case=row["pose"]
            rows.append(row); full.setdefault(case,{})[name]=trial
            print(case,name,"pass",row["last_30s_independent_stance_pass"],"sat %",
                  round(row["any_joint_saturated_percent"],2),flush=True)
    for case in states:
        select=[r for r in rows if r["pose"]==case]
        baseline=next(r for r in select if r["profile"]=="hardware_envelope")
        for row in select:
            row["base_height_change_vs_original_mm"]=1000*(row["last_2s_mean_base_height_m"]-
                                                           baseline["last_2s_mean_base_height_m"])
    meta=dict(snapshot=args.snapshot.name,snapshot_sha256=sha(args.snapshot),
              fitted_report=args.fitted_report.name,fitted_report_sha256=sha(args.fitted_report),
              box_dimensions_LWH_m=BOX,duration_per_run_s=DURATION,pd_hz=PD_HZ,
              mode="blend_to_nominal",transition_s=4,
              torque_units="symmetrical joint-side Nm, grouped hip / thigh / calf",
              notes="No robot I/O. First pose is the estimated real pose; second changes joint angles only in simulation to match reported four-foot contact. All other controller and physics settings unchanged.")
    write(args.output/"torque-limit-sweep-details.json",{**meta,"trials":full})
    write(args.output/"torque-limit-sweep.json",{**meta,"results":rows})


if __name__=="__main__":
    main()

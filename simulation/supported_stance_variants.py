"""Simulation on a measured box-supported pose, with explicit alternate initial states.

Compares slower joint-space transfers and symmetric lower standing targets. Does
not change the URDF or stored calibration. No physical robot I/O.
"""
import argparse
from concurrent.futures import ProcessPoolExecutor
from functools import lru_cache
import hashlib
import json
from pathlib import Path

from supported_hold import CONTRACT, DT, ORDER, mj, np, run, scene


@lru_cache(None)
def model(box):
    return scene(DT,support_box=box)


def trial(job):
    box, key, s, spec, out = job
    name, ramp, goal = spec
    model_ = model(box)
    return key, name, run(model_,s,box[2],"blend_to_nominal",out/(key+"-"+name+".csv"),40.,
                          torque_limits_nm=(5.,4.,8.),ramp_s=ramp,target_rad=goal)


def save(path, obj):
    path.write_text(json.dumps(obj,indent=2,allow_nan=False)+"\n",encoding="utf-8")


def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument("snapshot",type=Path)
    p.add_argument("fit_report",type=Path)
    p.add_argument("--output",required=True,type=Path)
    p.add_argument("--workers",type=int,default=4)
    a=p.parse_args()
    s=json.loads(a.snapshot.read_text())
    report=json.loads(a.fit_report.read_text())
    if report["snapshot_sha256"]!=hashlib.sha256(a.snapshot.read_bytes()).hexdigest():
        raise ValueError("fit must come from the same measured pose")
    box=tuple(report["box_length_width_height_m"])
    nominal=np.array([CONTRACT["standing_joint_angles_rad"][j] for j in ORDER])
    m=model(box)
    limits=np.array([m.joint(j).range for j in ORDER])
    q0=np.array(s["q_rad"])
    q_bounded=np.clip(q0,limits[:,0],limits[:,1])
    if np.max(np.abs(q_bounded-q0))>np.deg2rad(1.1):
        raise ValueError("This sensitivity case is only valid for the near-boundary pose")
    states={"boundary_sensitivity":{**s,"q_rad":q_bounded.tolist()}}
    if report["fit"]["fit_ok"]:
        states["four_foot_sensitivity"]={**s,"q_rad":report["fit"]["fitted_q_rad"]}
    specs=[("nominal_4s",4.,nominal.tolist()),("nominal_10s",10.,nominal.tolist()),
           ("low90_6s",6.,(nominal*.90).tolist()),("low80_6s",6.,(nominal*.80).tolist()),
           ("low75_6s",6.,(nominal*.75).tolist()),("low70_6s",6.,(nominal*.70).tolist()),
           ("lower_knee_6s",6.,(nominal*np.tile([1.,1.,.85],4)).tolist()),
           ("lower_thigh_6s",6.,(nominal*np.tile([1.,.80,1.],4)).tolist())]
    a.output.mkdir(parents=True,exist_ok=True)
    meta=dict(snapshot=a.snapshot.name,snapshot_sha256=report["snapshot_sha256"],box_length_width_height_m=box,
              origin="Assumed centered rigid box on flat floor; no measured absolute body height or foot forces.",
              states={"boundary_sensitivity":{"note":"Only the violating angle is moved to the URDF limit, in simulation only.",
                       "changes_deg":dict(zip(ORDER,np.rad2deg(q_bounded-q0))),"q_rad":q_bounded.tolist()},
                      "four_foot_sensitivity":{"note":"Synthetic four-foot fit, not a second measurement.",
                                              "fit":report["fit"]}},
              trials={})
    with ProcessPoolExecutor(a.workers) as pool:
        for key,name,t in pool.map(trial,[(box,key,state,spec,a.output) for spec in specs for key,state in states.items()]):
            meta["trials"].setdefault(name,{})[key]=t
            ta=t.get("last_30s_hold") or {}
            print(name,key,t.get("tested"),ta.get("pass"),ta.get("max_box_normal_N"),
                  t.get("final_2s",{}).get("mean_base_z_m"),flush=True)
            save(a.output/"results.json",meta)


if __name__=="__main__":
    main()

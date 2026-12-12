"""Export joint-side target angles and calculated torques from a completed shadow run."""
import csv
import hashlib
import json
import math
from pathlib import Path
import sys

AXES = [f"{leg}_{joint}" for leg in ("FR","FL","RR","RL") for joint in ("hip","thigh","calf")]

def summary(vals):
    a=sorted(vals)
    if not a: return None
    return dict(min=a[0],median=a[len(a)//2],p99=a[math.ceil(len(a)*0.99)-1],max=a[-1])

def export(folder):
    raw=(folder/"policy.ndjson").read_bytes()
    events=[json.loads(row) for row in raw.splitlines()]
    info=json.loads((folder/"acquisition.json").read_bytes())
    ready,= [r for r in events if r["kind"]=="ready"]
    samples=[r for r in events if r["kind"]=="shadow"]
    skips=[r for r in events if r["kind"]=="skip"]
    assert len(samples)==info["outputs"].get("shadow",0) and len(skips)==info["outputs"].get("skip",0)
    t0=next(r["t_us"] for r in events if "t_us" in r)
    with (folder/"targets-and-torques.csv").open("w",encoding="utf-8-sig",newline="") as f:
        w=csv.writer(f)
        w.writerow(["elapsed_s","policy_updated","in_start_pose_window"]+
                   [name+"_target_deg" for name in AXES]+[name+"_torque_Nm" for name in AXES])
        for row in samples:
            q,tau=row["target_rad"], row["torque_joint_nm"]
            assert len(q)==len(tau)==12 and all(map(math.isfinite,q+tau))
            w.writerow([f'{(row["t_us"]-t0)/1e6:.6f}',int(row["policy_step"]),int(row["in_start_pose_window"])]+
                       [f"{math.degrees(x):.5f}" for x in q]+[f"{x:.5f}" for x in tau])
    stats=dict(policy=ready["policy"],policy_log_sha256=hashlib.sha256(raw).hexdigest(),
               valid_samples=len(samples),skipped=len(skips),duration_s=info["duration_s"],
               policy_updates=sum(bool(r["policy_step"]) for r in samples),
               start_pose_samples=sum(bool(r["in_start_pose_window"]) for r in samples),
               history_resets=sum(bool(r["history_reset"]) for r in samples),
               skips_after_first_valid=sum(r["t_us"]>samples[0]["t_us"] for r in skips) if samples else None,
               inference_us=summary([r["inference_us"] for r in samples if r["policy_step"]]),
               pd_sample_interval_us=summary([r["sample_dt_us"] for r in samples if r["sample_dt_us"] is not None]),
               max_joint_age_plus_queue_ms=summary([max(r["joint_age_ms"])+r["queue_ms"] for r in samples]),
               imu_age_plus_queue_ms=summary([r["imu_age_ms"]+r["queue_ms"] for r in samples]),
               joint_stats={})
    if samples:
        for i,name in enumerate(AXES):
            q=[math.degrees(r["target_rad"][i]) for r in samples]
            tau=[r["torque_joint_nm"][i] for r in samples]
            limit=(14.5,14.5,17)[i%3]
            assert max(map(abs,tau)) <= limit+1e-7
            stats["joint_stats"][name]=dict(target_deg=[min(q),max(q)],torque_nm=[min(tau),max(tau)],
                at_torque_cap=sum(abs(x)>=limit-1e-7 for x in tau))
    (folder/"summary.json").write_text(json.dumps(stats,indent=2)+"\n",encoding="utf-8")
    return stats

if __name__=="__main__":
    print(json.dumps(export(Path(sys.argv[1])),indent=2))

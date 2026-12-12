"""Offline, single-motor retest of the V67 RL calf output shaft, in degrees."""
import argparse
from collections import Counter
import csv
import hashlib
import json
from pathlib import Path

from analyze_joint_sweep import Axis, DEG, config, finite, timestamp


def analyze_run(capture):
    capture = Path(capture)
    configs, provenance = config(capture.parent / "inputs")
    cfg = configs["RL","calf"]
    axis = Axis(cfg)
    first = last = prev_t = None
    counts = Counter()
    digest = hashlib.sha256()
    with capture.open("rb") as stream:
        for line in stream:
            if not line.endswith(b"\n"):
                counts["unterminated_trailing_line"] += 1
                break
            digest.update(line)
            counts["snapshots"] += 1
            try:
                r = json.loads(line)
                stamp = r["t_utc"]
                wt = timestamp(stamp)
                elapsed = r.get("t_elapsed_s",wt)
                if not finite(elapsed) or not isinstance(r["joints"],list):
                    raise ValueError("shape/time")
                if prev_t is not None and elapsed < prev_t:
                    axis.skip("time_reset")
                prev_t = elapsed
                first = first or stamp
                last = stamp
                rows = r["joints"]
                if len(rows)!=1:
                    axis.skip("missing_target" if not rows else "non_single_target")
                    continue
                x=rows[0]
                if not isinstance(x,dict) or (x.get("leg"),x.get("joint"))!=("RL","calf"):
                    axis.skip("bad_identity")
                    continue
                axis.take(x,stamp,elapsed,r.get("request_ms",0))
            except (KeyError,TypeError,ValueError,OverflowError):
                axis.skip("malformed")
    c = cfg
    width = c["urdf_max_deg"]-c["urdf_min_deg"]
    segments=[]
    for i,g in enumerate(axis.segments,1):
        span = (g["max"]-g["min"])/c["ratio"]
        has_width = g["n"]>=2 and g["consistent_frame_values"]
        # Turn ambiguity relates to the old zero, not to a contiguous
        # difference within the same epoch. Never shift by 360 on the fly.
        s={"segment":i,"first_utc":g["first_utc"],"last_utc":g["last_utc"],"fresh_frames":g["n"],
           "raw_min_deg":g["min"],"raw_max_deg":g["max"],"raw_min_at":g["min_at"],"raw_max_at":g["max_at"],
           "joint_span_deg":span,"width_usable":has_width,
           "width_minus_urdf_deg":span-width if has_width else None,"reference_turn_ambiguous":g["turn_ambiguous"],
           "gap_from_previous_s":timestamp(g["first_utc"])-timestamp(segments[-1]["last_utc"]) if segments else None,
           "sign_hypotheses":{}}
        for sign in (-1,1):
            model=axis.projection(sign,g)
            model["provisional_endpoints_usable"]=bool(has_width and not g["turn_ambiguous"] and model["geometry_branch_valid"])
            s["sign_hypotheses"][str(sign)]=model
        segments.append(s)
    best=max((s for s in segments if s["width_usable"]),key=lambda s:s["joint_span_deg"],default=None)
    status_path=capture.parent/"status.json"
    status=json.loads(status_path.read_bytes()) if status_path.exists() else {}
    stop=status.get("end_utc") if status.get("status")=="stopped" else None
    cutoff=stop or last
    coverage={"first_new_frame_seen_utc":segments[0]["first_utc"] if segments else None,
              "last_new_frame_seen_utc":segments[-1]["last_utc"] if segments else None,
              "no_new_frame_before_stop_s":max(0,timestamp(cutoff)-timestamp(segments[-1]["last_utc"])) if segments and cutoff else None,
              "cutoff_utc":cutoff,"cutoff_is_stop":bool(stop),"full_travel_verified":False}
    return {"schema":"v67-rl-calf-retest/v1","binding":{"leg":"RL","port":"CAN 3","spi":"spi4.1","id":3,"joint":"calf"},
            "input_file":capture.name,"input_sha256":digest.hexdigest(),**provenance,"first_utc":first,"last_utc":last,
            "snapshot_counts":dict(counts),"quality_counts":dict(axis.counts),"raw_deg_all_accepted_frames":axis.raw,
            "best_contiguous_segment":best["segment"] if best else None,
            "urdf_joint":c["urdf_joint"],"urdf_deg":[c["urdf_min_deg"],c["urdf_max_deg"]],"urdf_width_deg":width,
            "folded_reference_raw_deg":c["ref_rad"]*DEG,"folded_cad_knee_deg":c["anchor_rad"]*DEG,"ratio":c["ratio"],
            "assumed_sign":c["sign"],"installation_sign_verified":False,"unchanged_turn_reference_verified":False,
            "coverage":coverage,"segments":segments,"interpretation":"连续片段的角差除以外传动比即可与 URDF 跨度比较。绝对模型端点还假设方向、CAD 贴合角和旧多圈参考有效。掉线、疑似计圈重置时不跨段拼接行程。跨过 360° 但连续的新数值按多圈实数保留，不对读数自动加减整圈。手摆不能确认机械止挡或控制限位。"}


def save(rep,directory):
    d=Path(directory)
    d.mkdir(parents=True,exist_ok=True)
    js=d/"rl_calf_retest.json"
    tmp=js.with_suffix(".json.tmp")
    tmp.write_text(json.dumps(rep,ensure_ascii=False,allow_nan=False,indent=2)+"\n",encoding="utf8")
    tmp.replace(js)
    dest=d/"rl_calf_retest.csv"
    tmp=dest.with_suffix(".csv.tmp")
    def n(x):return "" if x is None else f"{x:.4f}"
    with tmp.open("w",encoding="utf-8-sig",newline="") as f:
        w=csv.writer(f)
        w.writerow(["腿","关节","板口","ID","连续片段","开始UTC","结束UTC","有效帧","原始最小°","原始最大°","关节跨度°","URDF下限°","URDF上限°","观测跨度减URDF宽°","正向假设","估算模型最小°","估算模型最大°","超下限°","超上限°","几何或计圈说明"])
        for s in rep["segments"]:
            for sign in (rep["assumed_sign"],-rep["assumed_sign"]):
                h=s["sign_hypotheses"][str(sign)]
                valid=h["provisional_endpoints_usable"]
                fields=[n(h[k]) if valid else "" for k in ("min_deg","max_deg","below_limit_deg","above_limit_deg")]
                w.writerow(["左后 RL","小腿","CAN3",3,s["segment"],s["first_utc"],s["last_utc"],s["fresh_frames"],
                            n(s["raw_min_deg"]),n(s["raw_max_deg"]),n(s["joint_span_deg"]),*map(n,rep["urdf_deg"]),n(s["width_minus_urdf_deg"]),
                            sign,*fields,("按旧计圈参考试算，安装方向待核" if valid else "该方向下分支、计圈或有效帧不足，不给端点")])
    tmp.replace(dest)
    return js,dest


if __name__=="__main__":
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument("capture",type=Path)
    parser.add_argument("--out-dir",type=Path)
    a=parser.parse_args()
    for out in save(analyze_run(a.capture),a.out_dir or a.capture.parent):
        print(out)

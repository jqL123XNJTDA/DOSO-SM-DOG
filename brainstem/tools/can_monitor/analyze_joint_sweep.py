"""Analyze a passive recording of /api/calibration. This module performs no I/O on the robot."""
import argparse
import csv
import hashlib
import json
import math
from collections import Counter
from datetime import datetime
from pathlib import Path
import xml.etree.ElementTree as ET


HERE = Path(__file__).absolute().parent
WS = HERE.parents[2]
AXES = ("hip", "thigh", "calf")
LABELS = {"hip": "髋", "thigh": "大腿", "calf": "小腿"}
WIRING = {"FR": (6, "spi1.1", 1), "FL": (6, "spi1.1", 4),
          "RR": (2, "spi4.0", 1), "RL": (3, "spi4.1", 1)}
DEG = 180 / math.pi


def finite(x):
    return type(x) in (int, float) and math.isfinite(x)


def timestamp(x):
    if not isinstance(x, str):
        raise ValueError("t_utc must be an ISO-8601 timestamp with an offset")
    dt = datetime.fromisoformat(x.replace("Z", "+00:00"))
    if dt.tzinfo is None:
        raise ValueError("t_utc is missing a UTC offset")
    return dt.timestamp()


def sha(data):
    return hashlib.sha256(data).hexdigest()


def config(input_dir=None):
    files = {
        "smalldog_v67.urdf": WS / "smalldog_v67/urdf/smalldog_v67.urdf",
        "joint_references.json": HERE / "calibration_model/live_references.json",
        "rigid_fold.json": HERE / "calibration_model/rigid_fold.json",
        "model_contract.json": WS / "smalldog_v67/config/model_contract.json",
    }
    signs = {"hip":1,"thigh":1,"calf":-1}
    use_snapshot = input_dir is not None and Path(input_dir).is_dir()
    archive = {}
    if use_snapshot:
        input_dir = Path(input_dir)
        files = {n:input_dir/n for n in files}
        archive = json.loads((input_dir/"assumptions.json").read_bytes())
        signs = archive["assumed_signs"]
        if set(signs)!=set(AXES) or any(type(x)!=int or x not in (-1,1) for x in signs.values()):
            raise ValueError("Invalid archived sign assumptions")
    blobs = {n:p.read_bytes() for n,p in files.items()}
    if use_snapshot and {n:sha(v) for n,v in blobs.items()}!=archive["input_sha256"]:
        raise ValueError("Archived input fingerprints do not match this run")
    urdf, rb, cb = (blobs[k] for k in ("smalldog_v67.urdf","joint_references.json","rigid_fold.json"))
    contract = json.loads(blobs["model_contract.json"])
    refs, cad, tree = json.loads(rb), json.loads(cb), ET.fromstring(urdf)
    if refs.get("schema") != "v67-manual-joint-observations/v1" or cad.get("urdf_sha256") != sha(urdf):
        raise ValueError("Reference or CAD/URDF version mismatch")
    ratio = contract["calf_total_ratio"]
    if not finite(ratio) or ratio <= 0:
        raise ValueError("Invalid calf output reduction")
    if use_snapshot and archive["ratio"]!={"hip":1,"thigh":1,"calf":ratio}:
        raise ValueError("Archived output reduction does not match model contract")
    out = {}
    for leg, (port, spi, first) in WIRING.items():
        l = refs["legs"][leg]
        for ix, joint in enumerate(AXES):
            r = l["joints"][joint]
            if (l["physical_can"], l["spi"], r["motor_id"]) != (port, spi, first + ix):
                raise ValueError(f"Reference wiring mismatch on {leg}-{joint}")
            name = leg.lower() + "_" + joint + "_joint"
            limit = tree.find(f"joint[@name='{name}']/limit")
            lo, hi = float(limit.get("lower")), float(limit.get("upper"))
            knee = joint == "calf"
            anchor = cad["legs"][leg]["model_rad"] if knee else r["intended_model_angle_rad"]
            op = cad["legs"][leg]["opening_deg"] if knee else None
            if not all(map(finite, (lo, hi, anchor, r["raw_rad"]))) or lo >= hi or (knee and not finite(op)):
                raise ValueError(f"Invalid geometry on {name}")
            out[(leg, joint)] = dict(leg=leg, joint=joint, urdf_joint=name,
                                     port="CAN " + str(port), spi=spi, id=first + ix,
                                     ref_rad=r["raw_rad"], anchor_rad=anchor, opening_deg=op,
                                     sign=signs[joint], ratio=ratio if knee else 1.0,
                                     urdf_min_deg=lo*DEG, urdf_max_deg=hi*DEG)
    return out, dict(urdf_sha256=sha(urdf), reference_sha256=sha(rb), rigid_fold_sha256=sha(cb),
                     model_contract_sha256=sha(blobs["model_contract.json"]),
                     input_source="archived_run_inputs" if use_snapshot else "workspace")


def update_extrema(s, v, mark):
    for key, wins in (("min", v < s.get("min", math.inf)), ("max", v > s.get("max", -math.inf))):
        if wins:
            s[key], s[key+"_at"] = v, mark


class Axis:
    def __init__(self, c):
        self.c, self.counts = c, Counter()
        self.raw, self.segments = {}, []
        self.last, self.cut = None, True

    def skip(self, why):
        self.counts[why] += 1
        self.cut = True

    def take(self, row, utc, t, request_ms=0):
        c = self.c
        if (row.get("spi"),row.get("port"),row.get("id")) != (c["spi"], c["port"], c["id"]) or type(row.get("id")) != int:
            return self.skip("bad_identity")
        if row.get("state") != "online":
            return self.skip("no_new_data")
        val, seq, age = row.get("raw_rad"), row.get("frame_seq"), row.get("age_ms")
        if not finite(val) or not finite(val*DEG) or type(seq) != int or seq < 0 or not finite(age):
            return self.skip("invalid")
        if not finite(request_ms) or request_ms < 0 or age < 0:
            return self.skip("invalid")
        age += request_ms
        if age >= 1000:
            return self.skip("expired")
        gap = self.cut
        if self.last:
            n0, v0, ts0 = self.last
            if n0 == seq:
                if v0 != val:
                    self.segments[-1]["consistent_frame_values"] = False
                    return self.skip("conflicting_same_frame")
                self.counts["duplicates"] += 1
                return
            if seq < n0:
                self.counts["sequence_reset"] += 1
                gap = True
            if abs(val-v0) >= math.pi:
                self.counts["jump_180deg"] += 1
                gap = True
            if (t-age/1000)-ts0 > 1:
                self.counts["gap_over_1s"] += 1
                gap = True
        else:
            gap = True
        dd = val - c["ref_rad"]
        # Same anti-aliasing rule as the display. An implausible turn is reported,
        # never removed from the raw record and never automatically wrapped.
        turn_bad = abs(dd) >= 2*math.pi-1e-9 or abs(dd/c["ratio"]) >= math.pi-1e-9
        if turn_bad:
            self.counts["ambiguous_reference_turn"] += 1
        if self.segments and self.segments[-1]["turn_ambiguous"] != turn_bad:
            gap = True
        if gap:
            self.segments.append({"first_utc":utc, "last_utc":utc,"n":0,
                                  "turn_ambiguous":turn_bad,"consistent_frame_values":True})
        self.last, self.cut = (seq, val, t-age/1000), False
        s = self.segments[-1]
        s["last_utc"] = utc
        s["n"] += 1
        mark = {"utc": utc, "frame_seq": seq, "age_ms": age}
        update_extrema(self.raw, val*DEG, mark)
        update_extrema(s, val*DEG, mark)
        self.counts["frames"] += 1

    def projection(self, sign, pack=None):
        c = self.c
        a, ref = c["anchor_rad"]*DEG, c["ref_rad"]*DEG
        raw = self.raw if pack is None else pack
        x,y = [a+sign*(raw[k]-ref)/c["ratio"] for k in ("min","max")]
        lo,hi = sorted((x,y))
        branch_ok = True
        if c["joint"] == "calf":
            side = 1 if c["leg"].endswith("R") else -1
            openings = [c["opening_deg"]+side*(v-a) for v in (lo,hi)]
            branch_ok = min(openings) >= -1e-6 and max(openings) <= 180+1e-6
        return {"sign":sign,"min_deg":lo,"max_deg":hi,"span_deg":hi-lo,
                "below_limit_deg":max(0,c["urdf_min_deg"]-lo),
                "above_limit_deg":max(0,hi-c["urdf_max_deg"]),
                "geometry_branch_valid":branch_ok and max(abs(lo),abs(hi)) <= 180+1e-6}

    def finish(self):
        c = self.c
        suspicious = any(self.counts[k] for k in (
            "bad_identity","duplicate_identity","conflicting_same_frame",
            "sequence_reset","jump_180deg","ambiguous_reference_turn"))
        n = self.counts["frames"]
        m = self.projection(c["sign"]) if n else None
        flip = self.projection(-c["sign"]) if n else None
        comparable = bool(n >= 2 and not suspicious and m["geometry_branch_valid"])
        eps_deg = 1e-6
        width = c["urdf_max_deg"]-c["urdf_min_deg"]
        span = m["span_deg"] if m else None
        delta = span-width if m else None
        usable = [g for g in self.segments if g["n"]>=2 and not g["turn_ambiguous"] and g["consistent_frame_values"]]
        best = max(usable,key=lambda g:g["max"]-g["min"],default=None)
        best_projection = self.projection(c["sign"],best) if best else None
        largest = best_projection["span_deg"] if best else None
        # The interval width is invariant to sign and reference. Require both extrema
        # within a contiguous segment for the stronger evidence classification.
        independent = bool(largest is not None and largest>width+eps_deg)
        if independent:
            evidence="continuous_width_exceeds_urdf" if comparable else "clean_segment_width_exceeds_urdf_full_run_uncertain"
        elif n>=2 and not suspicious and delta>eps_deg:
            evidence="width_exceeds_only_across_segments"
        elif comparable and max(m["below_limit_deg"],m["above_limit_deg"])>eps_deg:
            evidence="fits_width_but_shifted"
        elif comparable:
            evidence="within_limits_for_assumed_mapping"
        else:
            evidence="insufficient_or_uncertain"
        review = []
        if comparable:
            if m["below_limit_deg"] > eps_deg:
                review.append("下限")
            if m["above_limit_deg"] > eps_deg:
                review.append("上限")
        if not n:
            note = "无有效新帧"
        elif n < 2:
            note = "仅单帧，不能判断活动范围"
        elif not comparable:
            note = "接线、计圈连续性或模型分支待核，保留原始范围"
        elif review:
            note = "按所列方向假设，观测超出" + "、".join(review) + "；先复核安装方向和参考"
        else:
            note = "本次观测未超出该 URDF 范围，不据此缩小限位"
        if independent:
            note += "；同一连续片段的关节跨度大于 URDF，若传动比与关节映射正确，改正负号或零偏仍容不下两端"
        elif evidence=="width_exceeds_only_across_segments":
            note += "；仅跨片段合并后跨度超过 URDF，需复核中断期间的计圈连续性"
        elif evidence=="fits_width_but_shifted":
            note += "；观测跨度可容于 URDF，先区分参考偏移与单端真实越界"
        if m and m["span_deg"] < 1 and n>=2:
            note += "；本段观测跨度不足 1°，未展示明显摆动"
        if self.counts["gap_over_1s"] or self.counts["no_new_data"] or self.counts["missing"]:
            note += "；数据存在间断，可能漏记峰值"
        if best and not comparable:
            note += "；整体模型极值不用于对照，另列无异常连续片段"
        return {**c, "fresh_frames":n, "quality_counts":dict(self.counts), "segment_count":len(self.segments),
                "segments_raw_deg":self.segments,"raw_deg":self.raw, "assumed_model":m,
                "observed_joint_span_deg":span, "urdf_span_deg":width, "span_minus_urdf_deg":delta,
                "largest_contiguous_joint_span_deg":largest, "continuous_width_exceeds_urdf":independent,
                "best_clean_segment":best, "best_clean_segment_model":best_projection,
                "evidence_class":evidence,
                "opposite_sign_model":flip, "eligible_for_provisional_comparison":comparable,
                "sides_for_review":review,"note":note}


def analyze(capture, start=None, end=None):
    cfg, hashes = config(Path(capture).parent/"inputs")
    axes = {k: Axis(c) for k,c in cfg.items()}
    a,b = (timestamp(start) if start else -math.inf),(timestamp(end) if end else math.inf)
    if b < a:
        raise ValueError("End precedes start")
    digest, counts = hashlib.sha256(), Counter()
    first = last = None
    with Path(capture).open("rb") as f:
        for line in f:
            digest.update(line)
            if not line.strip():
                continue
            try:
                row = json.loads(line)
            except (UnicodeDecodeError,ValueError):
                counts["incomplete_or_invalid_last_line" if not line.endswith(b"\n") else "invalid_lines"]+=1
                for axis in axes.values(): axis.skip("malformed_snapshot")
                continue
            if not isinstance(row,dict) or not isinstance(row.get("joints"),list):
                counts["non_snapshots"]+=1
                continue
            utc=row.get("t_utc")
            try:
                t=timestamp(utc)
            except (TypeError,ValueError,OverflowError):
                counts["invalid_times"]+=1
                for axis in axes.values(): axis.skip("malformed_snapshot")
                continue
            if not a<=t<=b: continue
            mono = row.get("t_elapsed_s")
            if finite(mono) and mono>=0: t=mono
            first,last = first or utc, utc
            counts["snapshots"]+=1
            buckets={}
            for j in row["joints"]:
                if not isinstance(j,dict) or not isinstance(j.get("leg"),str) or not isinstance(j.get("joint"),str):
                    counts["unrecognized_rows"]+=1
                    continue
                k=j["leg"],j["joint"]
                if k not in axes:
                    counts["unrecognized_rows"]+=1
                    continue
                buckets.setdefault(k,[]).append(j)
            for k,x in axes.items():
                found=buckets.get(k,[])
                if len(found)!=1: x.skip("missing" if not found else "duplicate_identity")
                else: x.take(found[0],utc,t,row.get("request_ms",0))
    return {"schema":"v67-manual-sweep-analysis/v1","input":str(capture),"input_sha256":digest.hexdigest(),
            **hashes,"counts":dict(counts),"first_snapshot_utc":first,"last_snapshot_utc":last,
            "start_filter_utc":start,"end_filter_utc":end,
            "installation_signs_verified":False,"full_joint_travel_verified":False,"urdf_modified":False,
            "method":"原始极值仅取同一物理接线、新鲜、不同序号的 mechPos 帧。每个关节用自己的时序。模型角 = 模型参考角 + 方向 × (原始角 − 编码器参考角) / 外传动比。髋/大腿的模型参考角为 0，小腿采用忽略软包的 CAD 贴合参考。",
            "limitations":"正方向按最近提供的显示值推定。超限是复核候选，并非必改限位；静态数据或一次手摆不能证明机械止挡、安全运动范围或训练范围。采样间隔可漏记瞬时极值，原始多圈读数不自动展开或回卷。",
            "joints":[x.finish() for x in axes.values()]}


def write_outputs(report, dest):
    dest = Path(dest); dest.mkdir(parents=True,exist_ok=True)
    out_json, out_csv = dest/"joint_sweep_summary.json",dest/"joint_sweep_ranges.csv"
    # Atomic publication also lets the live monitor read previous results while recomputing.
    jtmp = out_json.with_suffix(".json.tmp")
    jtmp.write_text(json.dumps(report, ensure_ascii=False, allow_nan=False,indent=2)+"\n",encoding="utf-8")
    jtmp.replace(out_json)
    ctmp = out_csv.with_suffix(".csv.tmp")
    with ctmp.open("w",encoding="utf-8-sig",newline="") as f:
        w=csv.writer(f)
        w.writerow(["腿","关节","板口","SPI","ID","有效帧数","连续片段数","原始最小°","原始最大°",
                    "假设正向","外传动比","原始参考°","模型参考°","模型估算最小°","模型估算最大°",
                    "可信连续片段模型最小°","可信连续片段模型最大°","片段开始UTC","片段结束UTC",
                    "观测关节跨度°","URDF 跨度°","观测跨度减 URDF 跨度°","最大连续关节跨度°","连续跨度超出 URDF",
                    "URDF 下限°","URDF 上限°","超下限°","超上限°","反向假设最小°","反向假设最大°","反向假设几何分支","度数可初步对照","判读"])
        def num(v): return "" if v is None else f"{v:.4f}"
        for s in report["joints"]:
            r,m,opp=s["raw_deg"],s["assumed_model"] or {},s["opposite_sign_model"] or {}
            # Keep the all-run arithmetic projection in JSON for forensic inspection,
            # but don't present an invalid branch as a physical endpoint in the CSV.
            if not s["eligible_for_provisional_comparison"]: m,opp={},{}
            best,segment=s["best_clean_segment_model"] or {},s["best_clean_segment"] or {}
            w.writerow([s["leg"],LABELS[s["joint"]],s["port"],s["spi"],s["id"],s["fresh_frames"],s["segment_count"],
                        num(r.get("min")),num(r.get("max")),s["sign"],s["ratio"],num(s["ref_rad"]*DEG),
                        num(s["anchor_rad"]*DEG), num(m.get("min_deg")),num(m.get("max_deg")),
                        num(best.get("min_deg")) if best.get("geometry_branch_valid") else "",
                        num(best.get("max_deg")) if best.get("geometry_branch_valid") else "",
                        segment.get("first_utc",""),segment.get("last_utc",""),
                        num(s["observed_joint_span_deg"]),num(s["urdf_span_deg"]),num(s["span_minus_urdf_deg"]),
                        num(s["largest_contiguous_joint_span_deg"]),"是" if s["continuous_width_exceeds_urdf"] else "否",
                        num(s["urdf_min_deg"]),num(s["urdf_max_deg"]),num(m.get("below_limit_deg")),num(m.get("above_limit_deg")),
                        num(opp.get("min_deg")),num(opp.get("max_deg")),
                        ("分支可用，方向未核" if opp["geometry_branch_valid"] else "超出分支，不作端点") if opp else "",
                        "是" if s["eligible_for_provisional_comparison"] else "否",s["note"]])
    ctmp.replace(out_csv)
    return out_json,out_csv


if __name__=="__main__":
    cli=argparse.ArgumentParser(description=__doc__)
    cli.add_argument("capture",type=Path)
    cli.add_argument("--out-dir",type=Path)
    cli.add_argument("--start-utc")
    cli.add_argument("--end-utc")
    args=cli.parse_args()
    result=analyze(args.capture,args.start_utc,args.end_utc)
    for path in write_outputs(result,args.out_dir or args.capture.parent):
        print(path)

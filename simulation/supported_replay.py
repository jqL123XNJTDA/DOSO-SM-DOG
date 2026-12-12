"""Read box-standing experiment trajectories, preserving the trial's true initial conditions."""
import csv
import hashlib
import json
from types import SimpleNamespace

from run import ORDER, mj, np, scene
from supported_hold import ids


def load(report,snapshot,mode="blend_to_nominal",note=None):
    rep=json.loads(report.read_bytes())
    snap=json.loads(snapshot.read_bytes())
    if rep.get("snapshot_sha256") and hashlib.sha256(snapshot.read_bytes()).hexdigest()!=rep["snapshot_sha256"]:
        raise ValueError("report and source snapshot do not match")
    state=None
    if "states" in rep:
        spec,state=mode.split("/",1)
        case=rep["trials"][spec][state]; dims=rep["box_length_width_height_m"]
    elif "0" in rep["trials"]:
        tr=rep["trials"]["0"]
        case=tr[mode]; dims=(*rep["box_length_width_m"],tr["height_m"])
    else:
        case=rep["trials"][mode]; dims=rep["box_length_width_height_m"]
    if not case.get("tested") or not case.get("trajectory"):
        raise ValueError("no completed trajectory for this case; do not render an inferred motion")
    initial=case["initial"]
    q=np.asarray(initial["q_used_rad"])
    fitted=rep.get("fit",{}).get("fit_ok") or state=="four_foot_sensitivity"
    delta=np.rad2deg(np.max(abs(q-np.asarray(snap["q_rad"]))))
    origin=note or ("四足贴地几何拟合" if fitted else "仿真限位边界修正" if state=="boundary_sensitivity" else "测量姿态的近似起点" if delta>0.001 else "按实测关节角重建")
    if fitted or delta>0.001: origin+=f"（最大调整 {delta:.2f}°）"
    with (report.parent/case["trajectory"]).open() as stream:
        rows=[{k:float(v) for k,v in r.items()} for r in csv.DictReader(stream)]
    if not rows or len(dims)!=3: raise ValueError("incomplete experiment")
    m=scene(.001,support_box=tuple(dims)); d=mj.MjData(m); ix=ids(m)
    d.qpos[2]=initial["placed_base_z_m"]; d.qpos[3:7]=initial["orientation_wxyz"]
    d.qpos[ix["q"]]=q
    status=(case.get("last_30s_hold") or {}).get("pass")
    if status is None: status=case.get("independent_hold_last_two_seconds")
    return SimpleNamespace(model=m,data=d,ix=ix,dims=dims,case=case,rows=rows,origin=origin,passed=status,
                           outcome="独立站立通过" if status is True else "未通过独立站立" if status is False else "未评定")


def use_row(s,row):
    s.data.qpos[:7]=[row[k] for k in ("base_x_m","base_y_m","base_z_m","qw","qx","qy","qz")]
    s.data.qpos[s.ix["q"]]=[row[n] for n in ORDER]

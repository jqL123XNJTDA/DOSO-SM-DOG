"""Render the two poses of the local box-supported hold experiment, no hardware IO."""
import argparse
import csv
import json
from pathlib import Path
from PIL import Image, ImageDraw, ImageFont
from supported_replay import load, use_row
from run import ORDER, mj, np, scene


def make(report_path, snapshot_path, output, mode="blend_to_nominal", note=None):
    s=load(report_path,snapshot_path,mode,note)
    case=s.case; results=case["final_2s"]; length,width,h=s.dims
    m,d,ix,rows=s.model,s.data,s.ix,s.rows
    m.vis.global_.offwidth=720; m.vis.global_.offheight=440
    # Keep the support in muted orange and with identical colors in both views.
    m.geom_rgba[ix["box"]]=[.78,.45,.20,1.0]
    opt=mj.MjvOption(); opt.geomgroup[3]=0
    cam=mj.MjvCamera(); cam.azimuth=113; cam.elevation=-10
    cam.distance=1.0; cam.lookat[:]=[0,0,.185]
    def render():
        mj.mj_forward(m,d); rend.update_scene(d,camera=cam,scene_option=opt)
        return Image.fromarray(rend.render()).resize((632,386), Image.Resampling.LANCZOS)
    with mj.Renderer(m,height=440,width=720) as rend:
        first=render()
        end=rows[-1]
        use_row(s,end)
        last=render()

    im=Image.new("RGB",(1344,934),"#f4f6f6"); draw=ImageDraw.Draw(im)
    def txt(pos,s,size=20,color="#1c3032",bold=False):
        path=Path("C:/Windows/Fonts")/("msyhbd.ttc" if bold else "msyh.ttc")
        draw.text(pos,s,font=ImageFont.truetype(str(path),size),fill=color,stroke_width=0)
    txt((32,20),f"箱撑起身  ·  {s.outcome}",36,bold=True)
    txt((33,76),f"V67 自由基座仿真   /   盒高 {h*100:g} cm   /   假设顶面 {length*100:g} × {width*100:g} cm、位于躯干中央",21,"#455f62")
    for x,title,subtitle,frame in [(32,"起点 · 模型中的支撑姿态",s.origin,first),
                                   (680,f"终点 · 仿真第 {end['time_s']:g} 秒",s.outcome+"，实际受力未测。",last)]:
        draw.rounded_rectangle((x,129,x+632,651),radius=12,fill="white")
        txt((x+16,144),title,25,bold=True)
        im.paste(frame,(x,198)); txt((x+16,594),subtitle,19,"#34585c")
    draw.rounded_rectangle((32,678,1312,908),radius=12,fill="white")
    txt((52,695),"四足对照",24,bold=True)
    gaps=case["initial"]["initial_soles_above_ground_m"]; loads=results["avg_load_N"]
    txt((52,752),"起点脚底离地（模型）",19)
    txt((52,807),"末 2 秒平均承重（仿真）",19)
    for i,(k,label) in enumerate([("fr","右前 FR"),("fl","左前 FL"),("rr","右后 RR"),("rl","左后 RL")]):
        x=356+i*200
        txt((x,698),label,19,"#517073",True)
        txt((x,746),f"{1000*gaps[k]:.1f} mm",24,bold=True)
        txt((x,802),f"{loads[k]:.1f} N",24,"#116e59",True)
    y=866
    draw.line((52,y-8,1290,y-8),fill="#d7e3e2",width=1)
    txt((52,y),f"箱子末 2 秒最大法向力 {results['max_box_normal_N']:.1f} N。脚底间隙和承重均来自仿真，实机只测了电机角和 IMU。",18,"#476064")
    output.parent.mkdir(parents=True,exist_ok=True); im.save(output)


if __name__=="__main__":
    ap=argparse.ArgumentParser()
    for key in ("report","snapshot","output"): ap.add_argument(key,type=Path)
    ap.add_argument("--mode",default="blend_to_nominal")
    ap.add_argument("--origin-note")
    a=ap.parse_args(); make(a.report,a.snapshot,a.output,a.mode,a.origin_note)

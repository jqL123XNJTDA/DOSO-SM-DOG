"""Render the computed contact estimate with the original V67 STL and URDF.

Run after generating rigid_fold.json. The animation is a kinematic replay of
the fold, with neither gravity nor an actuator controller.
"""
import hashlib
import json
import math
import xml.etree.ElementTree as ET

import numpy as np
from PIL import Image, ImageDraw

from render_reference import HERE, URDF, axis_angle, fonts, mesh, origin, render, transform, vec


def make():
    result = json.loads((HERE / "rigid_fold.json").read_bytes())
    assert result["urdf_sha256"] == hashlib.sha256(URDF.read_bytes()).hexdigest()
    entry = result["legs"]["FR"]
    end = entry["model_rad"]
    doc = ET.parse(URDF).getroot()
    links, joints = {}, {}
    for name in ("thigh", "calf", "foot"):
        joint = doc.find(f'joint[@name="fr_{name}_joint"]')
        child = joint.find("child").get("link")
        joints[name] = (origin(joint.find("origin")), vec(joint.find("axis").get("xyz")) if joint.get("type") != "fixed" else None)
        links[name] = []
        for v in doc.findall(f'link[@name="{child}"]/visual'):
            g = v.find("geometry/mesh")
            pts = mesh(URDF.parent / g.get("filename")) * vec(g.get("scale", "1 1 1"))
            links[name].append(transform(origin(v.find("origin")), pts))
    marker = origin(doc.find('link[@name="fr_foot_Link"]/collision[@name="foot_contact"]/origin'))
    colors = {"thigh":[.10,.58,.51], "calf":[.88,.50,.20], "foot":[.24,.27,.27]}

    def pose(q):
        frames, draws, t = {}, [], np.eye(4)
        for name in ("thigh", "calf", "foot"):
            fixed, axis = joints[name]
            t = t @ fixed
            if name == "calf":
                t[:3,:3] = t[:3,:3] @ axis_angle(axis, q)
            frames[name] = t.copy()
            for vs in links[name]:
                draws.append((transform(t, vs).astype("f"), np.array(colors[name])))
        anchors = [frames["thigh"][:3,3], frames["calf"][:3,3], (frames["foot"] @ marker)[:3,3]]
        return draws, anchors

    start = math.radians(40)
    extreme = [p.reshape(-1,3) for q in np.linspace(start, end, 9) for p,c in pose(q)[0]]
    framing = np.stack([np.min([a.min(0) for a in extreme],axis=0),np.max([a.max(0) for a in extreme],axis=0)])
    ink, muted, amber = "#173d38", "#526660", "#a94c17"
    frames = []
    for q in np.linspace(start, end, 24):
        draws, anchors = pose(q)
        img, project = render(draws,[0,-1,0],(530,318),framing_points=framing)
        plate = Image.new("RGB",(834,444),(244,247,245))
        plate.paste(img,(36,82)); d=ImageDraw.Draw(plate)
        def text(x,y,s,size,color=ink,bold=False): d.text((x,y),s,font=fonts(size,bold),fill=color)
        text(26,12,"V67  刚体收拢仿真",30,ink,True)
        text(28,58,"右前腿正侧面   /   大腿固定，小腿绕膝轴转动",16,muted)
        ps = [tuple((project(p)[:2]+[36,82]).round().astype(int)) for p in anchors]
        h,k,f=ps
        kh,kf=anchors[0]-anchors[1],anchors[2]-anchors[1]
        a=math.degrees(math.atan2(-kf[2],kf[0])-math.atan2(-kh[2],kh[0]))
        for endpt,c in [(h,"#176157"),(f,amber)]:
            d.line([k,endpt],fill="white",width=5); d.line([k,endpt],fill=c,width=2)
        for p in ps:
            x,y=p;d.ellipse((x-4,y-4,x+4,y+4),fill="white",outline=ink,width=2)
        x,y=k
        d.arc([x-34,y-34,x+34,y+34],start=0,end=a,fill=amber,width=3)
        if q == end:
            name = "thigh_calf" if entry["contact_pair"]=="thigh-calf" else "thigh_foot"
            xyz = anchors[1] + np.asarray(entry[name]["xyz_mm_at_intersection"])/1000
            px,py = (project(xyz)[:2]+[36,82]).round().astype(int)
            d.ellipse((px-6,py-6,px+6,py+6),outline="#ae3150",width=3)
            d.line([(px+5,py-5),(px+64,py-65),(px+92,py-65)], fill="#ae3150",width=2)
            text(px+28,py-94,"初次接触处",16,"#8b253f",True)
        text(560,106,"中心线夹角",17,muted)
        text(558,133,f"{a:.1f}°",42,amber,True)
        text(560,218,"右膝模型角",17,muted)
        text(558,244,f"{math.degrees(q):+.2f}°",32,ink,True)
        text(560,310,"大腿",16,"#176157",True); text(625,310,"小腿",16,amber,True)
        text(28,408,"使用原始 STL，忽略外部软包。该姿态仅用于只读显示，不作为实机限位。",16,muted)
        frames.append(plate)
    assert abs(a-entry["opening_deg"]) < .02
    out = HERE.parents[3] / "simulation"
    frames[-1].save(out/"v67-rigid-fold.webp","WEBP",quality=94)
    frames[0].save(out/"v67-rigid-fold.gif","GIF",save_all=True,append_images=frames[1:],
                   loop=0,duration=[650]+[85]*(len(frames)-2)+[1900],disposal=2)
    print(len(frames),"frames;",round(a,4),"degrees opening")


if __name__ == "__main__":
    make()

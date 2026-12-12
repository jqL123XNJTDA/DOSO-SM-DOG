"""Render the static V67 calibration plate from original CAD, without robot I/O.

From the workspace root run:
    python brainstem/tools/can_monitor/calibration_model/render_reference.py
Requires NumPy, Numba, Pillow and Chinese fonts (e.g. Microsoft YaHei).
"""
import math
import os
from pathlib import Path
import struct
import xml.etree.ElementTree as ET

import numpy as np
from numba import njit
from PIL import Image, ImageDraw, ImageFont

HERE = Path(os.path.abspath(__file__)).parent
URDF = HERE.parents[3] / "smalldog_v67/urdf/smalldog_v67.urdf"
STL = np.dtype([("n", "<f4", 3), ("p", "<f4", (3, 3)), ("a", "<u2")])
KNEE = math.radians(38.894121)


def vec(v):
    return np.fromstring(v, sep=" ")


def axis_angle(a, q):
    a = np.asarray(a) / np.linalg.norm(a)
    x, y, z = a
    k = np.array([[0, -z, y], [z, 0, -x], [-y, x, 0]])
    return np.eye(3) + np.sin(q) * k + (1-np.cos(q)) * k @ k


def origin(elem):
    t = np.eye(4)
    if elem is not None:
        t[:3, 3] = vec(elem.get("xyz", "0 0 0"))
        r, p, y = vec(elem.get("rpy", "0 0 0"))
        t[:3, :3] = axis_angle([0, 0, 1], y) @ axis_angle([0, 1, 0], p) @ axis_angle([1, 0, 0], r)
    return t


def transform(t, pts):
    return pts @ t[:3, :3].T + t[:3, 3]


def mesh(path):
    raw = path.read_bytes()
    if len(raw) == 84 + 50 * struct.unpack_from("<I", raw, 80)[0]:
        return np.frombuffer(raw, STL, offset=84)["p"]
    return np.asarray([line.split()[1:4] for line in raw.splitlines()
                       if line.lstrip().startswith(b"vertex ")], dtype=np.float32).reshape(-1, 3, 3)


def scene():
    tree = ET.parse(URDF).getroot()
    frames = {"base_link": np.eye(4)}
    pending = list(tree.findall("joint"))
    while pending:
        for j in pending.copy():
            parent, child = j.find("parent").get("link"), j.find("child").get("link")
            if parent not in frames:
                continue
            result = frames[parent] @ origin(j.find("origin"))
            if j.get("type") == "revolute":
                q = 0.
                if "_calf_" in j.get("name"):
                    q = KNEE if j.get("name")[:2] in ("fr", "rr") else -KNEE
                lim = j.find("limit")
                assert float(lim.get("lower")) <= q <= float(lim.get("upper"))
                result[:3, :3] = result[:3, :3] @ axis_angle(vec(j.find("axis").get("xyz")), q)
            frames[child] = result
            pending.remove(j)
    draws, anchors = [], {}
    for link in tree.findall("link"):
        name = link.get("name")
        for v in link.findall("visual"):
            t = frames[name] @ origin(v.find("origin"))
            g = v.find("geometry")[0]
            if g.tag == "mesh":
                tris = mesh(URDF.parent / g.get("filename")) * vec(g.get("scale", "1 1 1"))
            elif g.tag == "box":
                corners = np.array([[i, j, k] for k in [-1, 1] for j in [-1, 1] for i in [-1, 1]]) * vec(g.get("size"))/2
                tris = corners[np.array([[0,2,1],[2,3,1],[0,1,4],[1,5,4],[4,5,6],[5,7,6],
                                         [2,6,3],[6,7,3],[0,4,2],[2,4,6],[1,3,5],[3,7,5]])]
            else:
                raise ValueError(g.tag)
            rgba = vec(v.find("material/color").get("rgba"))
            draws.append((transform(t, tris).astype("f"), rgba[:3]))
        if name.endswith("_foot_Link"):
            leg = name[:2]
            foot = (frames[name] @ origin(link.find('collision[@name="foot_contact"]/origin')))[:3, 3]
            anchors[leg] = [frames[leg+"_thigh_Link"][:3,3], frames[leg+"_calf_Link"][:3,3], foot]
            a, k, f = anchors[leg]
            assert abs(a[2]-k[2]) < 1e-7 and a[0]>k[0]
            angle = math.degrees(math.atan2(k[2]-f[2], f[0]-k[0]))
            assert abs(angle-60) < .02, (leg, angle)
    return draws, anchors


@njit
def paint(raster, depth, p, colors):
    height,width = raster.shape[:2]
    for i in range(p.shape[0]):
        ax,ay,az = p[i,0]
        bx,by,bz = p[i,1]
        cx,cy,cz = p[i,2]
        e1x,e1y,e2x,e2y = bx-ax,by-ay,cx-ax,cy-ay
        d = e1x*e2y-e2x*e1y
        if abs(d)<.001: continue
        lx,hx=max(0,math.ceil(min(ax,bx,cx))),min(width-1,math.floor(max(ax,bx,cx)))
        ly,hy=max(0,math.ceil(min(ay,by,cy))),min(height-1,math.floor(max(ay,by,cy)))
        for y in range(ly,hy+1):
            for x in range(lx,hx+1):
                l=((x-ax)*e2y-(y-ay)*e2x)/d
                m=(e1x*(y-ay)-e1y*(x-ax))/d
                if l>=0 and m>=0 and l+m<=1:
                    z=az+l*(bz-az)+m*(cz-az)
                    if z>depth[y,x]:
                        depth[y,x]=z
                        for ch in range(3): raster[y,x,ch]=colors[i,ch]


def unit(v):
    v = np.asarray(v)
    return v / np.linalg.norm(v)


def render(draws, direction, size=(712,360), framing_points=None):
    width,height=size
    v=unit(direction); r=unit(np.cross([0,0,1],v)); u=unit(np.cross(v,r))
    basis=np.array([r,-u,v],dtype="f")
    lows,highs=[],[]
    for pts,_ in draws:
        projected=pts.reshape(-1,3) @ basis.T
        lows.append(projected.min(0)); highs.append(projected.max(0))
    lo,hi=np.min(lows,0),np.max(highs,0)
    if framing_points is not None:
        fixed=np.asarray(framing_points) @ basis.T
        lo,hi=fixed.min(0),fixed.max(0)
    mid=(hi+lo)/2; scale=min((width-63)/(hi[0]-lo[0]), (height-56)/(hi[1]-lo[1]))
    def project(p):
        z=(p @ basis.T)-mid
        z[...,0]=width/2+scale*z[...,0];z[...,1]=height/2+scale*z[...,1]
        return z
    ss=2
    ras=np.full((height*ss,width*ss,3),245,dtype=np.uint8)
    ras[:]=[244,247,245]
    dep=np.full(ras.shape[:2],-10.,dtype="f")
    sun=unit([.35,-.52,1]); fill=unit([-.8,.6,.5]); half=unit(v+sun)
    for pts,rgb in draws:
        n=np.cross(pts[:,1]-pts[:,0],pts[:,2]-pts[:,0])
        n/=np.maximum(np.linalg.norm(n,axis=1)[:,None],1e-15)
        n*=np.where((n@v)<0,-1.,1.)[:,None]
        shade=.46+.51*np.maximum(n@sun,0)+.17*np.maximum(n@fill,0)+.08*np.maximum(n@v,0)
        gloss=33*np.maximum(n@half,0)**16
        color=(rgb[None,:]*255*shade[:,None]+gloss[:,None]).clip(0,255).astype("u1")
        tri=project(pts); tri[...,:2]*=ss
        paint(ras,dep,tri,color)
    # Screen-space contact shading makes overlapping housings distinguishable.
    shade=np.zeros(dep.shape,dtype="f")
    for radius in (3,9,18):
        for dx,dy in [(radius,0),(-radius,0),(0,radius),(0,-radius)]:
            dz=np.roll(dep,(dy,dx),(0,1))-dep
            shade += np.clip((dz-.002)/.016,0,1)*np.clip(1-dz/.12,0,1)
    ras=(ras*(1-.024*shade[...,None])).astype("u1")
    return Image.fromarray(ras).resize(size,Image.Resampling.LANCZOS), project


def fonts(size,bold=False):
    names=[os.environ.get("REFERENCE_FONT_BOLD" if bold else "REFERENCE_FONT",""),
           "C:/Windows/Fonts/msyhbd.ttc" if bold else "C:/Windows/Fonts/msyh.ttc",
           "/usr/share/fonts/opentype/noto/NotoSansCJK-Bold.ttc" if bold else "/usr/share/fonts/opentype/noto/NotoSansCJK-Regular.ttc"]
    return ImageFont.truetype(next(n for n in names if n and Path(n).exists()),size)


def main():
    draws,anchors=scene()
    total=sum(len(x) for x,c in draws)
    canvas=Image.new("RGB",(1560,830),"#edf4f0"); d=ImageDraw.Draw(canvas)
    ink="#173b36"; muted="#49695e"; green="#117957"; amber="#b14e0d"
    d.rectangle((0,0,1560,150),fill="#143831")
    def text(x,y,v,sz=20,color=ink,bold=False):
        d.text((x,y),v,font=fonts(sz,bold),fill=color)
    text(42,18,"V67   /   机械标定参考",18,"#a8e7be",True)
    text(40,48,"整机参考摆位",45,"#ffffff",True)
    text(395,76,"机身水平    ·    四脚悬空    ·    电机失能",24,"#c9e8d8")
    text(1218,83,"URDF 机械模型   /   静态视图",17,"#c9e8d8")
    for pos,title,desc,eye in [
            (32,"01   整机斜视","从右前上方观察，四腿采用相同的几何摆位。",[.64,-1.25,.72]),
            (792,"02   右侧正投影","右前腿对照两个转轴中心和脚垫球心，机头朝右。",[0,-1,0])]:
        d.rounded_rectangle((pos,175,pos+735,682),radius=17,fill="#ffffff",outline="#d3e1d9",width=1)
        text(pos+19,189,title,24,ink,True)
        pic,proj=render(draws,eye)
        ox,oy=pos+12,246
        canvas.paste(pic,(ox,oy))
        text(pos+24,626,desc,18,muted)
        if pos==792:
            a,k,f=anchors["fr"]
            xy=lambda pt: tuple((proj(pt)[:2]+(ox,oy)).round().astype(int))
            A,K,F=xy(a),xy(k),xy(f)
            # Distinct guide stroke outlines stay visible on white or dark motor covers.
            for c,th in [("#ffffff",6),(green,3)]:
                d.line([K,A],fill=c,width=th)
            for c,th in [("#ffffff",6),(amber,3)]:
                d.line([K,F],fill=c,width=th)
            for P in (K,A,F):
                x,y=P; d.ellipse((x-5,y-5,x+5,y+5),fill="#ffffff",outline=ink,width=2)
            x,y=K
            d.arc((x-56,y-56,x+56,y+56),start=0,end=60,fill=amber,width=4)
            d.rounded_rectangle((x+54,y+13,x+102,y+41),6,fill="#fff5e8")
            text(x+58,y+9,"60°",19,amber,True)
            for p,l,dx,dy in [(A,"大腿转轴",4,-37),(K,"膝轴",-56,-34),(F,"脚垫球心",8,3)]:
                label=fonts(16,True)
                tx,ty=p[0]+dx,p[1]+dy
                box=d.textbbox((tx,ty),l,font=label)
                d.rounded_rectangle((box[0]-4,box[1]-2,box[2]+4,box[3]+2),4,fill="#f3f6f1")
                d.text((tx,ty),l,font=label,fill=ink)
            text(pos+571,202,"机头向前  →",16,green,True)
    d.rounded_rectangle((32,704,1527,795),radius=14,fill="#deebe3",outline="#cbded0")
    text(51,716,"摆位基准",20,ink,True)
    text(183,718,"髋侧摆 0°    ·    大腿从转轴到膝轴水平向后    ·    从向前水平线量到脚垫球心连线为 60°",21,ink)
    text(184,754,"对应模型膝角    右侧 +38.89°    /    左侧 −38.89°       模型参考角与电机原始读数需分别记录。",17,muted)
    target=HERE/"reference.webp"
    canvas.save(target,"WEBP",quality=93,method=6)
    print(f"{target}: {target.stat().st_size:,} bytes; {total:,} source triangles; all four side projections verified at 60 degrees")


if __name__=="__main__":
    main()

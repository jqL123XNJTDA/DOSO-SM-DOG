"""Draw the three measurement landmarks on an orthographic view of the V67 CAD.

The illustrative joint angles only keep the three landmarks visible.
They do not define the physical folded reference.
"""
import math
import xml.etree.ElementTree as ET

import numpy as np
from PIL import Image, ImageDraw

from render_reference import HERE, URDF, axis_angle, fonts, mesh, origin, render, transform, vec


def make():
    leg = "fr"
    doc = ET.parse(URDF).getroot()
    frames = {"base_link": np.eye(4)}
    for name, deg in (("hip", 0), ("thigh", -15), ("calf", 38), ("foot", 0)):
        j = doc.find(f'joint[@name="{leg}_{name}_joint"]')
        t = frames[j.find("parent").get("link")] @ origin(j.find("origin"))
        if deg:
            t[:3, :3] = t[:3, :3] @ axis_angle(vec(j.find("axis").get("xyz")), math.radians(deg))
        frames[j.find("child").get("link")] = t
    draws = []
    for suffix in ("thigh", "calf", "foot"):
        name = leg + "_" + suffix + "_Link"
        link = doc.find(f'link[@name="{name}"]')
        for vis in link.findall("visual"):
            g = vis.find("geometry/mesh")
            tris = mesh(URDF.parent / g.get("filename")) * vec(g.get("scale", "1 1 1"))
            pts = transform(frames[name] @ origin(vis.find("origin")), tris)
            draws.append((pts.astype("f"), vec(vis.find("material/color").get("rgba"))[:3]))
    foot = doc.find('link[@name="fr_foot_Link"]/collision[@name="foot_contact"]/origin')
    xyz = [frames["fr_thigh_Link"][:3, 3], frames["fr_calf_Link"][:3, 3],
           (frames["fr_foot_Link"] @ origin(foot))[:3, 3]]
    pic, proj = render(draws, [0, -1, 0], size=(660, 342))
    plate = Image.new("RGB", (864, 534), (244, 247, 245))
    offset = np.array([94, 104])
    plate.paste(pic, tuple(offset))
    d = ImageDraw.Draw(plate)
    ink, teal, orange = "#193d38", "#007f73", "#ae4820"
    d.text((26, 12), "贴合时量这个夹角", font=fonts(33, True), fill=ink)
    d.text((27, 65), "V67 右前腿正侧投影   /   图中姿势仅示意取点", font=fonts(21), fill="#415951")
    h, k, f = [tuple((proj(p)[:2] + offset).round().astype(int)) for p in xyz]
    for p, c in [(h, teal), (f, orange)]:
        d.line([k, p], fill="white", width=8)
        d.line([k, p], fill=c, width=4)
    def angle(p): return math.degrees(math.atan2(p[1]-k[1], p[0]-k[0]))
    angles = [angle(h), angle(f)]
    assert 40 < angles[1] - angles[0] < 100
    x, y = k
    arc = (x-66, y-66, x+66, y+66)
    d.arc(arc, start=angles[0], end=angles[1], fill="white", width=7)
    d.arc(arc, start=angles[0], end=angles[1], fill=orange, width=4)
    def badge(p, txt, dx, dy, c):
        x, y = p
        d.ellipse((x-6, y-6, x+6, y+6), fill="white", outline=c, width=3)
        pos = (x+dx, y+dy)
        box = d.textbbox(pos, txt, font=fonts(20, True))
        d.rounded_rectangle((box[0]-7,box[1]-3,box[2]+7,box[3]+3), radius=7, fill="#fffffc", outline=c)
        d.text(pos, txt, font=fonts(20, True), fill=c)
    badge(h, "H  大腿转轴中心", 14, -30, teal)
    badge(k, "K  膝轴中心", -85, -48, ink)
    badge(f, "F  脚垫球心", 17, -11, orange)
    d.text((24, 461), "沿膝轴看这一条腿。以 K 为顶点，量 K→H 与 K→F 的内夹角。", font=fonts(22, True), fill=ink)
    d.text((24, 502), "大腿可以倾斜。镜头与膝轴平行，取轴心与球心，避开软包外缘。", font=fonts(17), fill="#415951")
    out = HERE / "fold_landmarks.webp"
    plate.save(out, "WEBP", quality=93, method=6)
    print(out, h, k, f, out.stat().st_size)


if __name__ == "__main__":
    make()

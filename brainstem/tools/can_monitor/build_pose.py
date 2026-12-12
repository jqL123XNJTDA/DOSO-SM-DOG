"""Bake the supplied URDF visual geometry into one offline WebGL page."""
import base64
import json
import re
import struct
import xml.etree.ElementTree as ET
from pathlib import Path
import numpy as np

HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[2] / "smalldog_v67"
URDF = ROOT / "urdf/smalldog_v67.urdf"


def vec(node, key, default=(0., 0., 0.)):
    return list(map(float, node.get(key).split())) if node is not None and node.get(key) else list(default)


def origin(el):
    o = el.find("origin")
    return [vec(o, "xyz"), vec(o, "rpy")]


def stl(p):
    b = p.read_bytes()
    if len(b) >= 84 and 84 + 50*struct.unpack_from("<I", b, 80)[0] == len(b):
        fmt = np.dtype([("normal", "<f4", 3), ("v", "<f4", (3,3)), ("attr", "<u2")])
        return np.frombuffer(b[84:], dtype=fmt)["v"].reshape(-1, 3)
    return np.array([v.split() for v in re.findall(rb"\bvertex\s+([^\r\n]+)", b)], dtype=float)


def mesh(g):
    if g.tag == "mesh":
        points = stl(URDF.parent / g.get("filename")) * vec(g, "scale", (1,1,1))
    elif g.tag == "box":
        coords = np.array([[x,y,z] for x in (-1,1) for y in (-1,1) for z in (-1,1)]) * np.array(vec(g,"size"))/2
        faces = [[0,2,3],[0,3,1],[4,5,7],[4,7,6],[0,1,5],[0,5,4],[2,6,7],[2,7,3],[0,4,6],[0,6,2],[1,3,7],[1,7,5]]
        points = coords[faces].reshape(-1,3)
    else:
        raise ValueError(g.tag)
    # Vertex clustering keeps small STL parts while reducing the large machined links.
    keys = np.rint(points / .003).astype(np.int32)
    _, mapping = np.unique(keys, axis=0, return_inverse=True)
    mapping = mapping.ravel()
    counts = np.bincount(mapping)
    vertices = np.stack([np.bincount(mapping, weights=points[:,i])/counts for i in range(3)], axis=1)
    triangles = mapping.reshape(-1,3)
    a,b,c = triangles.T
    triangles = triangles[(a!=b)&(a!=c)&(b!=c)]
    _, keep = np.unique(np.sort(triangles,axis=1),axis=0,return_index=True)
    triangles = triangles[keep]
    assert len(vertices)<65536 and np.max(np.abs(vertices))<3.27
    enc = lambda a:base64.b64encode(a.tobytes()).decode()
    return [enc(np.rint(vertices*10000).astype("<i2")),enc(triangles.astype("<u2"))]


def build():
    tree = ET.parse(URDF)
    links = []
    joints = []
    for link in tree.findall("link"):
        for v in link.findall("visual"):
            color = vec(v.find("material/color"), "rgba", (.48,.52,.55,1))[:3]
            links.append([link.get("name"), origin(v), color, *mesh(list(v.find("geometry"))[0])])
    for j in tree.findall("joint"):
        joints.append(dict(name=j.get("name"),parent=j.find("parent").get("link"),child=j.find("child").get("link"),
                           origin=origin(j),axis=vec(j.find("axis"),"xyz"),fixed=j.get("type")=="fixed"))
    refs = {k.strip(): float(v) for k,v in (line.split(":") for line in (ROOT/"config/standing_pose.yaml").read_text().splitlines() if line.strip())}
    contract = json.loads((ROOT/"config/model_contract.json").read_text())
    model = dict(meshes=links,joints=joints,refs=refs,calfRatio=contract["calf_total_ratio"])
    html = (HERE/"pose.template.html").read_text(encoding="utf8").replace("/*MODEL_DATA*/null",json.dumps(model,separators=(",",":")))
    (HERE/"pose.html").write_text(html,encoding="utf8")
    print(len(links),"visuals;",len(refs),"movable joints;",len(html),"characters")


if __name__ == "__main__":
    build()

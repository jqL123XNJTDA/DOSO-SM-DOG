"""Export V67 URDF visuals into a static browser bundle. Run with Python and NumPy.

The binary is little-endian. Each mesh has float32 XYZ positions (meters in
visual coordinates) and uint16 triangle indices. Offsets in JSON are bytes.
Only the visual surfaces are simplified. Joint axes, transforms, limits and
foot-contact sphere centers are taken directly from the source URDF.
"""
import hashlib
import json
import os
import re
import struct
from pathlib import Path
import xml.etree.ElementTree as ET

import numpy as np


HERE = Path(os.path.abspath(__file__)).parent
ROOT = HERE.parents[3] / "smalldog_v67"
URDF = ROOT / "urdf" / "smalldog_v67.urdf"
CELL = .0016  # Visual surfaces only. Never quantize the joint or marker frames.


def vector(node, key, default):
    return list(map(float, node.get(key).split())) if node is not None and node.get(key) else list(default)


def origin(node):
    o = node.find("origin")
    return dict(xyz=vector(o, "xyz", (0, 0, 0)), rpy=vector(o, "rpy", (0, 0, 0)))


def stl(data):
    if len(data) >= 84 and 84 + 50 * struct.unpack_from("<I", data, 80)[0] == len(data):
        fmt = np.dtype([("normal", "<f4", 3), ("points", "<f4", (3, 3)), ("attr", "<u2")])
        result = np.frombuffer(data, offset=84, dtype=fmt)["points"].reshape(-1, 3)
    else:
        result = np.array([r.split() for r in re.findall(rb"\bvertex\s+([^\r\n]+)", data)], dtype=float)
    if not len(result) or len(result) % 3 != 0 or not np.isfinite(result).all():
        raise ValueError("Invalid STL triangles")
    return result


def cube(size):
    xyz = np.array([[-1,-1,-1],[1,-1,-1],[1,1,-1],[-1,1,-1],
                    [-1,-1,1],[1,-1,1],[1,1,1],[-1,1,1]]) * np.array(size) / 2.
    faces = [[0,3,2],[0,2,1],[4,5,6],[4,6,7],[0,1,5],[0,5,4],
             [1,2,6],[1,6,5],[2,3,7],[2,7,6],[3,0,4],[3,4,7]]
    return xyz, np.array(faces, dtype=np.int64)


def triangulate(points, cell):
    # For small meshes weld identical vertices without any grid reduction.
    if len(points) < 12000:
        vertices, inverse = np.unique(points, return_inverse=True, axis=0)
    else:
        grid = np.rint(points / cell).astype(np.int64)
        grid -= grid.min(axis=0)
        spans = grid.max(axis=0) + 1
        keys = (grid[:, 0] * spans[1] + grid[:, 1]) * spans[2] + grid[:, 2]
        _, inverse = np.unique(keys, return_inverse=True)
        inverse = inverse.reshape(-1)
        counts = np.bincount(inverse)
        vertices = np.stack([np.bincount(inverse, weights=p) / counts for p in points.T], axis=1)
    faces = inverse.reshape(-1, 3)
    a, b, c = faces.T
    faces = faces[(a != b) & (b != c) & (a != c)]
    n = len(vertices)
    ordered = np.sort(faces, axis=1)
    _, first = np.unique((ordered[:, 0] * n + ordered[:, 1]) * n + ordered[:, 2], return_index=True)
    faces = faces[np.sort(first)]
    triangles = vertices[faces]
    normals = np.cross(triangles[:, 1] - triangles[:, 0], triangles[:, 2] - triangles[:, 0])
    faces = faces[np.einsum("ij,ij->i", normals, normals) > 1.e-30]
    used, inverse = np.unique(faces.ravel(), return_inverse=True)
    return vertices[used], inverse.reshape(-1, 3)


def make():
    tree = ET.parse(str(URDF))
    blob = bytearray()
    model = dict(formatVersion=1, root="base_link", units="m", axes={"forward":"+X","left":"+Y","up":"+Z"},
                 source="smalldog_v67/urdf/smalldog_v67.urdf",
                 urdfSha256=hashlib.sha256(URDF.read_bytes()).hexdigest(),
                 links=[], joints=[], meshes={}, feet={})
    def write(array, dtype):
        blob.extend(b'\0' * (-len(blob) % 4))
        start = len(blob)
        blob.extend(np.asarray(array, dtype=dtype).tobytes())
        return start
    for link in tree.findall("link"):
        name = link.attrib["name"]
        item = dict(name=name, visuals=[])
        for i, vis in enumerate(link.findall("visual")):
            geo, = list(vis.find("geometry"))
            key = name + "-" + str(i)
            scale = vector(geo, "scale", [1,1,1])
            if geo.tag == "box":
                vertices, faces = cube(vector(geo, "size", []))
                meta = dict(primitive="box")
            elif geo.tag == "mesh":
                f = Path(os.path.abspath(URDF.parent / geo.attrib["filename"]))
                data = f.read_bytes()
                points = stl(data) * scale
                cell = CELL
                vertices, faces = triangulate(points, cell)
                while len(vertices) > 65535:
                    cell *= 1.25
                    vertices, faces = triangulate(points, cell)
                # Validate both sides of the bounding box against original CAD in meters.
                error = np.max(np.abs(np.array([vertices.min(0)-points.min(0),vertices.max(0)-points.max(0)])))
                if error > 2 * cell:
                    raise ValueError("Lost silhouette: %s / %.4f m" % (key, error))
                meta = dict(source=f.relative_to(ROOT).as_posix(), sourceScale=scale,
                            sourceSha256=hashlib.sha256(data).hexdigest(), sourceTriangles=len(points)//3)
            else:
                raise ValueError("Unsupported URDF geometry: " + geo.tag)
            if not len(vertices) or not len(faces) or faces.max() > 65534:
                raise ValueError("Invalid indexed mesh: " + key)
            model["meshes"][key] = dict(posOffset=write(vertices,"<f4"), vertexCount=len(vertices),
                                        indexOffset=write(faces,"<u2"), indexCount=int(faces.size), **meta)
            item["visuals"].append(dict(mesh=key, name=vis.get("name", key), **origin(vis),
                                        color=vector(vis.find("material/color"), "rgba", [.5,.5,.5,1]),
                                        scale=[1,1,1]))
        model["links"].append(item)
        contact = link.find("collision[@name='foot_contact']")
        if contact is not None:
            model["feet"][name[:2].upper()] = dict(link=name, **origin(contact),
                    radius=float(contact.find("geometry/sphere").attrib["radius"]))
    for j in tree.findall("joint"):
        joint = dict(name=j.attrib["name"], type=j.attrib["type"], parent=j.find("parent").attrib["link"],
                     child=j.find("child").attrib["link"], **origin(j), axis=vector(j.find("axis"), "xyz", [0,0,0]))
        if joint["type"] != "fixed":
            joint.update({k:float(j.find("limit").attrib[k]) for k in ("lower","upper")})
        model["joints"].append(joint)
    assert len(model["meshes"]) == 36 and len(model["links"]) == 19
    assert len(model["joints"]) == 18 and sum(j["type"]=="revolute" for j in model["joints"]) == 12
    assert set(model["feet"]) == {"FR", "FL", "RR", "RL"}
    for meta in model["meshes"].values():
        assert meta["posOffset"] % 4 == meta["indexOffset"] % 4 == 0
        assert meta["indexOffset"] + meta["indexCount"] * 2 <= len(blob)
    model["binarySha256"]=hashlib.sha256(blob).hexdigest()
    (HERE/"model.bin").write_bytes(blob)
    (HERE/"model.json").write_bytes((json.dumps(model, ensure_ascii=False, separators=(",",":"))+"\n").encode("utf8"))
    print("%d visuals, %d triangles, %.2f MB" % (len(model["meshes"]),
          sum(m["indexCount"]//3 for m in model["meshes"].values()), len(blob)/1.e6))


if __name__ == "__main__":
    make()

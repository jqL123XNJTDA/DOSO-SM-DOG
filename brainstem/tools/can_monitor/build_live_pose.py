"""Bundle the pose viewer for the existing HTTP services (standard library only).

Run next to the viewer sources. The model manifest and mesh stay external so
the fixed reference viewer and the live viewer share exactly the same CAD.
"""
import base64
import json
import math
from pathlib import Path

HERE = Path(__file__).absolute().parent
ASSETS = HERE / "calibration_model"
REF_NAME = "live_references.json"


def once(doc, tag, replacement):
    if doc.count(tag) != 1:
        raise ValueError(f"Expected one occurrence of {tag!r}")
    return doc.replace(tag, replacement, 1)


def build():
    html = (ASSETS / "live.html").read_text("utf-8")
    html = once(html, "<head>", '<head><base href="/calibration-model/">')
    diagram = base64.b64encode((ASSETS / "fold_landmarks.webp").read_bytes()).decode("ascii")
    html = once(html, 'src="./fold_landmarks.webp"', 'src="data:image/webp;base64,' + diagram + '"')
    css = (ASSETS / "live.css").read_text("utf-8")
    if "</style" in css.lower():
        raise ValueError("Unexpected style closing tag")
    html = once(html, '<link rel="stylesheet" href="./live.css">', "<style>" + css + "</style>")
    raw = json.loads((ASSETS / REF_NAME).read_bytes())
    if raw["schema"] != "v67-manual-joint-observations/v1":
        raise ValueError("Unknown reference schema")
    ref = json.dumps(raw, allow_nan=False, ensure_ascii=True, separators=(",", ":")).replace("<", r"\u003c")
    inline = ['<script type="application/json" id="live-embedded-references">' + ref + "</script>"]
    cad = json.loads((ASSETS / "rigid_fold.json").read_bytes())
    model = json.loads((ASSETS / "model.json").read_bytes())
    if (cad["schema"] != "v67-rigid-fold/v1" or cad["urdf_sha256"] != model["urdfSha256"]
            or set(cad["legs"]) != {"FL", "FR", "RL", "RR"}):
        raise ValueError("CAD fold result does not match the displayed V67 model")
    for leg, v in cad["legs"].items():
        if not math.isfinite(v["model_rad"]) or not (0 < v["opening_deg"] < 180):
            raise ValueError(f"Invalid fold estimate for {leg}")
    geometry = json.dumps(cad, allow_nan=False, ensure_ascii=True, separators=(",", ":")).replace("<", r"\u003c")
    inline.append('<script type="application/json" id="live-embedded-rigid-fold">' + geometry + "</script>")
    for name in ("live_math.js", "fold_geometry.js", "live_viewer.js"):
        src = (ASSETS / name).read_text("utf-8")
        if "</script" in src.lower():
            raise ValueError(f"Unexpected script closing tag in {name}")
        html = once(html, f'<script defer src="./{name}"></script>', "")
        inline.append("<script>\n" + src + "\n</script>")
    return once(html, "</body>", "\n".join(inline) + "\n</body>").encode("utf-8")


if __name__ == "__main__":
    data = build()
    out = HERE / "pose.html"
    out.write_bytes(data)
    print(f"Built {out.name} ({len(data)} bytes)")

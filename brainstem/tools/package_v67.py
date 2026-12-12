"""Bundle and verify the RK3588 ARM64 build artifacts and the read-only runner."""
import argparse
import hashlib
from pathlib import Path
import tarfile
import tempfile


def digest(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def package(build, dest):
    repo = Path(__file__).resolve().parents[1]
    files = {}
    for name in ("bin/doso-brainstem", "bin/lope12_sim", "bin/lope12_shadow", "lib/libonnxruntime.so"):
        src = build / name
        with src.open("rb") as inp:
            h = inp.read(20)
        if h[:6] != b"\x7fELF\x02\x01" or int.from_bytes(h[18:20], "little") != 183:
            raise ValueError(f"{src} is not an AArch64 ELF")
        files[name] = src
    for name in ("rk3588-lope12.env", "can-up.py", "v67-calibration.json",
                 "v67-can-links.py", "v67-can-setup.conf", "v67-can-guard.conf"):
        files["deploy/" + name] = repo / "deploy" / name
    files["v67-calibration.json"] = files["deploy/v67-calibration.json"]
    for name in ("v67_shadow_capture.py", "v67_shadow_imu.py", "lope12_calibration.py", "summarize_v67_shadow.py"):
        files["tools/" + name] = repo / "tools" / name
    for name in ("LICENSE", "ThirdPartyNotices.txt"):
        files["licenses/ONNXRuntime-" + name] = build / "lib" / name
    files["docs/rk3588-lope12.md"] = repo / "docs/rk3588-lope12.md"
    for name in ("policy.onnx", "policy.yaml", "golden.json"):
        model = repo / "models/lope12/lope12_stand_up" / name
        files[model.relative_to(repo).as_posix()] = files["model/" + name] = model
    dest = dest.resolve()
    # Replace only after every member's contents, permissions and architecture verify.
    with tempfile.NamedTemporaryFile(dir=dest.parent, prefix=dest.stem, suffix=".tmp", delete=False) as tmp:
        tmp_path = Path(tmp.name)
    try:
        with tarfile.open(tmp_path, "w:gz", compresslevel=5) as archive:
            for name, p in files.items():
                info = archive.gettarinfo(str(p), arcname=name)
                info.mode = 0o755 if name.startswith("bin/") else 0o644
                info.uid = info.gid = 0
                info.uname = info.gname = "root"
                with p.open("rb") as src:
                    archive.addfile(info, src)
        with tarfile.open(tmp_path, "r:gz") as archive:
            if set(archive.getnames()) != set(files):
                raise ValueError("archive contains unexpected paths")
            for name, src in files.items():
                member = archive.getmember(name)
                mode = 0o755 if name.startswith("bin/") else 0o644
                out = archive.extractfile(member)
                if not member.isfile() or member.mode != mode or hashlib.sha256(out.read()).hexdigest() != digest(src):
                    raise ValueError(f"{name} did not verify")
        tmp_path.replace(dest)
    finally:
        if tmp_path.exists():
            tmp_path.unlink()
    print(f"{dest}  {dest.stat().st_size} bytes  SHA256 {digest(dest)}  ({len(files)} members verified)")


if __name__ == "__main__":
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--build", required=True, type=Path)
    ap.add_argument("--output", required=True, type=Path)
    args = ap.parse_args()
    package(args.build, args.output)

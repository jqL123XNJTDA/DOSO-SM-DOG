#!/usr/bin/env python3
"""Package universal ARM64 (GLIBC >= 2.31) DOSO Brainstem release archives.

Produces deterministic, POSIX-permissioned `.tar.gz` archives that work identically
on Ubuntu 20.04 (Jetson NX), Ubuntu 22.04 (RDK S100), and Ubuntu 24.04+:
  - doso-brainstem-<tag>-linux-arm64.tar.gz   (bin/doso-brainstem, bin/doso-cli, manifest/release JSON, SHA256SUMS)
  - doso-gestures-<tag>.tar.gz                (data/gestures/{index.json,library.json}, SHA256SUMS)
  - doso-models-<tag>.tar.gz                  (4 RL policy packages + ONNX + golden + SHA256SUMS)
  - SHA256SUMS.txt                            (top-level checksums for all tarballs)
  - RELEASE_NOTES.md                          (generated summary for GitHub Release)
"""

from __future__ import annotations

import argparse
import gzip
import hashlib
import io
import json
import pathlib
import subprocess
import sys
import tarfile
from datetime import datetime, timezone

TEXT_EXTENSIONS = {".json", ".yaml", ".yml", ".txt", ".md", ".env", ".sh", ".py", ".conf", ".service", ".rules"}
FIXED_MTIME = 1700000000  # deterministic tar mtime for reproducible checksums


def sha256_bytes(data: bytes) -> str:
    return hashlib.sha256(data).hexdigest()


def verify_aarch64_elf(data: bytes, label: str) -> None:
    if len(data) < 20 or not data.startswith(b"\x7fELF"):
        raise SystemExit(f"Expected Linux ELF binary for {label}")
    ei_class = data[4]
    ei_data = data[5]
    if ei_class != 2 or ei_data != 1:
        raise SystemExit(
            f"Expected 64-bit little-endian ELF for {label}, got class={ei_class} data={ei_data}"
        )
    e_machine = int.from_bytes(data[18:20], "little")
    if e_machine != 183:  # EM_AARCH64
        raise SystemExit(
            f"Expected AArch64 ELF (e_machine=183) for {label}, got e_machine={e_machine}"
        )


def normalize_policy_yaml_for_ota(raw_yaml: str) -> bytes:
    out_lines: list[str] = []
    replaced = False
    for line in raw_yaml.replace("\r\n", "\n").splitlines():
        stripped = line.lstrip()
        if not replaced and stripped.startswith("file:"):
            indent = line[: len(line) - len(stripped)]
            out_lines.append(f'{indent}file: "model.onnx"')
            replaced = True
        else:
            out_lines.append(line)
    return ("\n".join(out_lines) + "\n").encode("utf-8")


def build_standalone_policy_entries(pkg_dir: pathlib.Path) -> list[tuple[str, bytes, int]]:
    yaml_path = pkg_dir / "policy.yaml"
    if not yaml_path.is_file():
        raise SystemExit(f"Missing policy.yaml in {pkg_dir}")
    raw_yaml = yaml_path.read_text(encoding="utf-8")
    model_rel = "model.onnx"
    for line in raw_yaml.splitlines():
        s = line.strip()
        if s.startswith("file:"):
            model_rel = s.split(":", 1)[1].strip().strip('"').strip("'")
            break
    onnx_path = (pkg_dir / model_rel).resolve()
    if not onnx_path.is_file():
        raise SystemExit(f"Missing ONNX model referenced by {yaml_path}: {onnx_path}")
    entries: list[tuple[str, bytes, int]] = [
        ("policy.yaml", normalize_policy_yaml_for_ota(raw_yaml), 0o644),
        ("model.onnx", onnx_path.read_bytes(), 0o644),
    ]
    golden_path = pkg_dir / "golden.json"
    if golden_path.is_file():
        entries.append(("golden.json", read_normalized(golden_path), 0o644))
    return entries


def read_normalized(path: pathlib.Path) -> bytes:
    raw = path.read_bytes()
    if path.suffix.lower() in TEXT_EXTENSIONS:
        raw = raw.replace(b"\r\n", b"\n")
    return raw


def add_bytes_to_tar(tf: tarfile.TarFile, arcname: str, data: bytes, mode: int) -> str:
    info = tarfile.TarInfo(name=arcname)
    info.size = len(data)
    info.mode = mode
    info.uid = 0
    info.gid = 0
    info.uname = "root"
    info.gname = "root"
    info.mtime = FIXED_MTIME
    tf.addfile(info, io.BytesIO(data))
    return sha256_bytes(data)


def write_tar_gz(out_path: pathlib.Path, entries: list[tuple[str, bytes, int]]) -> str:
    sums_lines: list[str] = []
    with (
        out_path.open("wb") as raw_f,
        gzip.GzipFile(filename="", mode="wb", fileobj=raw_f, mtime=FIXED_MTIME) as gz_f,
        tarfile.open(fileobj=gz_f, mode="w", format=tarfile.GNU_FORMAT) as tf,
    ):
        for arcname, data, mode in entries:
            digest = add_bytes_to_tar(tf, arcname, data, mode)
            sums_lines.append(f"{digest}  {arcname}")
        sums_bytes = ("\n".join(sums_lines) + "\n").encode("utf-8")
        add_bytes_to_tar(tf, "SHA256SUMS", sums_bytes, 0o644)
    return sha256_bytes(out_path.read_bytes())


def detect_git_commit(repo_root: pathlib.Path) -> str:
    try:
        return (
            subprocess.check_output(
                ["git", "-C", str(repo_root), "rev-parse", "--short", "HEAD"],
                stderr=subprocess.DEVNULL,
            )
            .decode("utf-8")
            .strip()
        )
    except Exception:
        return "unknown"


def main() -> int:
    parser = argparse.ArgumentParser(description="Package DOSO Brainstem universal ARM64 release assets")
    parser.add_argument("--tag", required=True, help="Release tag (e.g. v0.0.4)")
    parser.add_argument("--commit", default=None, help="Short git commit SHA")
    parser.add_argument(
        "--bin-dir",
        required=True,
        help="Directory containing cross-built aarch64 `doso-brainstem` and `doso-cli`",
    )
    parser.add_argument("--out-dir", default="dist", help="Output directory for release archives")
    parser.add_argument("--repo-root", default=None, help="Repository root (defaults to parent of scripts/)")
    parser.add_argument(
        "--publish",
        action="store_true",
        help="Also publish/update the GitHub Release via `gh release create/upload`",
    )
    parser.add_argument("--repo", default="Kitjesen/brainstem", help="GitHub repo for --publish")
    parser.add_argument(
        "--sync-ota",
        action="store_true",
        help="Also run scripts/publish_cloud_ota.py to upload to private OSS, register Cloud OTA, and start canary rollout",
    )
    parser.add_argument("--ota-channel", default="auto", help="Channel for --sync-ota (auto/stable/qa/dev)")
    parser.add_argument("--auto-rollout", default="canary", choices=("canary", "none"), help="Auto-rollout mode for --sync-ota")
    parser.add_argument(
        "--policy-packages",
        action="store_true",
        help="Also emit deterministic Channel B standalone policy_package tarballs (doso-policy-<name>-<tag>.tar.gz)",
    )
    args = parser.parse_args()

    repo_root = (
        pathlib.Path(args.repo_root).resolve()
        if args.repo_root
        else pathlib.Path(__file__).resolve().parent.parent
    )
    bin_dir = pathlib.Path(args.bin_dir).resolve()
    out_dir = pathlib.Path(args.out_dir).resolve()
    out_dir.mkdir(parents=True, exist_ok=True)

    tag = args.tag.strip()
    if not tag.startswith("v"):
        raise SystemExit(f"Tag must start with 'v', got: {tag!r}")
    commit = (args.commit or detect_git_commit(repo_root)).strip()
    built_at = datetime.now(timezone.utc).strftime("%Y-%m-%dT%H:%M:%SZ")

    bs_bin = bin_dir / "doso-brainstem"
    cli_bin = bin_dir / "doso-cli"
    for p in (bs_bin, cli_bin):
        if not p.is_file():
            raise SystemExit(f"Missing required ARM64 binary: {p}")

    bs_bytes = bs_bin.read_bytes()
    cli_bytes = cli_bin.read_bytes()
    verify_aarch64_elf(bs_bytes, "doso-brainstem")
    verify_aarch64_elf(cli_bytes, "doso-cli")

    manifest_obj = {
        "version": tag,
        "release_id": tag,
        "commit": commit,
        "target": "aarch64-unknown-linux-gnu.2.31",
        "compat": "Linux aarch64 (Ubuntu 20.04 / 22.04 / 24.04+, GLIBC >= 2.31)",
        "built_at_utc": built_at,
    }
    release_obj = {
        "release_id": tag,
        "version": tag,
        "commit": commit,
        "target": "aarch64-unknown-linux-gnu.2.31",
    }
    manifest_bytes = (json.dumps(manifest_obj, indent=2) + "\n").encode("utf-8")
    release_bytes = (json.dumps(release_obj, indent=2) + "\n").encode("utf-8")

    # Collect 35-gesture library entries first so both the core OTA archive and standalone tarball share them
    gestures_dir = repo_root / "data" / "gestures"
    gesture_entries: list[tuple[str, bytes, int]] = []
    for name in ("index.json", "library.json"):
        p = gestures_dir / name
        if not p.is_file():
            raise SystemExit(f"Missing gesture file: {p}")
        gesture_entries.append((f"data/gestures/{name}", read_normalized(p), 0o644))

    # 1. Core universal ARM64 binary + bundled gestures tarball (atomic OTA package)
    bs_tar_name = f"doso-brainstem-{tag}-linux-arm64.tar.gz"
    bs_tar_path = out_dir / bs_tar_name
    bs_tar_sha = write_tar_gz(
        bs_tar_path,
        [
            ("bin/doso-brainstem", bs_bytes, 0o755),
            ("bin/doso-cli", cli_bytes, 0o755),
            ("manifest.json", manifest_bytes, 0o644),
            ("release.json", release_bytes, 0o644),
            *gesture_entries,
        ],
    )

    # 2. Standalone 35-gesture library tarball (normalized LF)
    gestures_tar_name = f"doso-gestures-{tag}.tar.gz"
    gestures_tar_path = out_dir / gestures_tar_name
    gestures_tar_sha = write_tar_gz(gestures_tar_path, gesture_entries)

    # 3. 4 canonical RL policy packages tarball
    models_root = repo_root / "models"
    model_rel_paths = [
        "operator_modes.json",
        "thunder_flat_w5_model89999_static_b1_arm64.onnx",
        "thunder_cts_moe_v39_model61128_static_b1_arm64.onnx",
        "height/height_th3f11_policy.onnx",
        "recovery/model.json",
        "recovery/policy_estimator_actor.onnx",
        "profiles/flat_w5_model89999_kp80_policy_zero_20260929.json",
        "profiles/cts_v39_model61128_inherited_pd_20261023.json",
        "packages/flat_w5/policy.yaml",
        "packages/flat_w5/golden.json",
        "packages/stairs_cts_v39/policy.yaml",
        "packages/stairs_cts_v39/golden.json",
        "packages/height_th3f11/policy.yaml",
        "packages/height_th3f11/golden.json",
        "packages/recovery_v89/policy.yaml",
        "packages/recovery_v89/golden.json",
    ]
    model_entries: list[tuple[str, bytes, int]] = []
    for rel in model_rel_paths:
        p = models_root / rel
        if not p.is_file():
            raise SystemExit(f"Missing model file: {p}")
        model_entries.append((f"models/{rel}", read_normalized(p), 0o644))
    models_tar_name = f"doso-models-{tag}.tar.gz"
    models_tar_path = out_dir / models_tar_name
    models_tar_sha = write_tar_gz(models_tar_path, model_entries)

    # 3b. Optional standalone Channel B `policy_package` tarballs (self-contained root policy.yaml + model.onnx + golden.json + SHA256SUMS)
    policy_tar_records: list[tuple[str, pathlib.Path, str]] = []
    if args.policy_packages:
        for pkg_name in ("flat_w5", "stairs_cts_v39", "height_th3f11", "recovery_v89"):
            pkg_dir = models_root / "packages" / pkg_name
            pkg_entries = build_standalone_policy_entries(pkg_dir)
            pkg_tar_name = f"doso-policy-{pkg_name}-{tag}.tar.gz"
            pkg_tar_path = out_dir / pkg_tar_name
            pkg_tar_sha = write_tar_gz(pkg_tar_path, pkg_entries)
            policy_tar_records.append((pkg_name, pkg_tar_path, pkg_tar_sha))

    # 4. Top-level SHA256SUMS.txt
    top_sums_lines = [
        f"{bs_tar_sha}  {bs_tar_name}",
        f"{gestures_tar_sha}  {gestures_tar_name}",
        f"{models_tar_sha}  {models_tar_name}",
    ]
    for _, pkg_tar_path, pkg_tar_sha in policy_tar_records:
        top_sums_lines.append(f"{pkg_tar_sha}  {pkg_tar_path.name}")
    top_sums = "\n".join(top_sums_lines) + "\n"
    sums_path = out_dir / "SHA256SUMS.txt"
    sums_path.write_bytes(top_sums.encode("utf-8"))

    # 5. Structured Release Notes
    policy_notes_rows = "".join(
        f"| `{pkg_tar_path.name}` | Channel B standalone policy `{pkg_name}` (`policy.yaml`, `model.onnx`, `golden.json`, `SHA256SUMS`) | `{pkg_tar_sha}` |\n"
        for pkg_name, pkg_tar_path, pkg_tar_sha in policy_tar_records
    )
    notes = f"""## DOSO Brainstem {tag}

- **Commit**: `{commit}`
- **Binary Target**: `aarch64-unknown-linux-gnu.2.31` (Universal Linux ARM64)
- **OS Compatibility**: Ubuntu 20.04 (Jetson Xavier NX, GLIBC 2.31), Ubuntu 22.04 (RDK S100/S100P, GLIBC 2.35), Ubuntu 24.04+

### Release Assets

| Asset | Contents | SHA-256 |
|---|---|---|
| `{bs_tar_name}` | `bin/doso-brainstem`, `bin/doso-cli`, `data/gestures/{{index,library}}.json`, `manifest.json`, `release.json`, `SHA256SUMS` | `{bs_tar_sha}` |
| `{gestures_tar_name}` | 35 onboard gestures (`data/gestures/{{index,library}}.json`, LF) | `{gestures_tar_sha}` |
| `{models_tar_name}` | 4 RL policy packages (`flat_w5`, `stairs_cts_v39`, `height_th3f11` [`0.15~0.44m`, `vx 1.5 / vy 0.6 / yaw 1.0`], `recovery_v89`) | `{models_tar_sha}` |
{policy_notes_rows}| `SHA256SUMS.txt` | Top-level archive checksums | — |

### Embedded Binary Checksums

- `doso-brainstem`: `{sha256_bytes(bs_bytes)}` ({len(bs_bytes):,} bytes)
- `doso-cli`: `{sha256_bytes(cli_bytes)}` ({len(cli_bytes):,} bytes)

### Quick Install on Robot (Ubuntu 20.04 / 22.04+)

```bash
REL="/opt/doso/components/brainstem/releases/{tag}"
sudo mkdir -p "$REL"
sudo tar -xzf {bs_tar_name} -C "$REL"
sudo ln -sfn "$REL" /opt/doso/components/brainstem/current
sudo ln -sfn /opt/doso/components/brainstem/current /opt/doso/current
sudo systemctl restart doso-brainstem.service
```
"""
    notes_path = out_dir / "RELEASE_NOTES.md"
    notes_path.write_bytes(notes.encode("utf-8"))

    print(f"PACKAGED_TAG={tag}")
    print(f"ASSET_BRAINSTEM={bs_tar_path} sha256={bs_tar_sha}")
    print(f"ASSET_GESTURES={gestures_tar_path} sha256={gestures_tar_sha}")
    print(f"ASSET_MODELS={models_tar_path} sha256={models_tar_sha}")
    for pkg_name, pkg_tar_path, pkg_tar_sha in policy_tar_records:
        print(f"ASSET_POLICY_{pkg_name.upper()}={pkg_tar_path} sha256={pkg_tar_sha}")

    if args.publish:
        assets = [
            str(bs_tar_path),
            str(gestures_tar_path),
            str(models_tar_path),
            *(str(p) for _, p, _ in policy_tar_records),
            str(sums_path),
        ]
        check = subprocess.run(
            ["gh", "release", "view", tag, "--repo", args.repo],
            stdout=subprocess.DEVNULL,
            stderr=subprocess.DEVNULL,
        )
        if check.returncode == 0:
            subprocess.check_call(
                ["gh", "release", "upload", tag, "--repo", args.repo, "--clobber", *assets]
            )
            subprocess.check_call(
                ["gh", "release", "edit", tag, "--repo", args.repo, "--notes-file", str(notes_path)]
            )
        else:
            subprocess.check_call(
                [
                    "gh",
                    "release",
                    "create",
                    tag,
                    "--repo",
                    args.repo,
                    "--title",
                    f"DOSO Brainstem {tag}",
                    "--notes-file",
                    str(notes_path),
                    *assets,
                ]
            )
        print(f"PUBLISHED_RELEASE=https://github.com/{args.repo}/releases/tag/{tag}")

    if args.sync_ota:
        sync_script = pathlib.Path(__file__).resolve().parent / "publish_cloud_ota.py"
        subprocess.check_call(
            [
                sys.executable,
                str(sync_script),
                "--tag",
                tag,
                "--archive",
                str(bs_tar_path),
                "--channel",
                args.ota_channel,
                "--hw-rev",
                "arm64-universal",
                "--auto-rollout",
                args.auto_rollout,
                "--overwrite",
            ]
        )
    return 0


if __name__ == "__main__":
    sys.exit(main())

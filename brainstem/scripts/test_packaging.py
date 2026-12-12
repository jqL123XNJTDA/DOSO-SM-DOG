#!/usr/bin/env python3
"""Unit tests for Brainstem OTA release and Channel B policy packagers."""

from __future__ import annotations

import pathlib
import subprocess
import sys
import tarfile
import tempfile
import unittest


REPO_ROOT = pathlib.Path(__file__).resolve().parent.parent


class TestBrainstemPackagers(unittest.TestCase):
    def test_export_doso_policy_pack_ota_is_deterministic_and_self_contained(self) -> None:
        script = REPO_ROOT / "tools" / "export_doso_policy.py"
        pkg_dir = REPO_ROOT / "models" / "packages" / "flat_w5"
        with tempfile.TemporaryDirectory() as td:
            td_path = pathlib.Path(td)
            tar1 = td_path / "flat1.tar.gz"
            tar2 = td_path / "flat2.tar.gz"
            for out in (tar1, tar2):
                res = subprocess.run(
                    [
                        sys.executable,
                        str(script),
                        "pack-ota",
                        "--pkg-dir",
                        str(pkg_dir),
                        "--out",
                        str(out),
                    ],
                    check=True,
                    capture_output=True,
                    text=True,
                )
                self.assertIn("POLICY_OTA_SHA256=", res.stdout)

            self.assertEqual(
                tar1.read_bytes(),
                tar2.read_bytes(),
                "Channel B policy_package tarball must be byte-deterministic",
            )
            with tarfile.open(tar1, "r:gz") as tf:
                names = tf.getnames()
                self.assertEqual(
                    names, ["policy.yaml", "model.onnx", "golden.json", "SHA256SUMS"]
                )
                yaml_txt = tf.extractfile("policy.yaml").read().decode("utf-8")
                self.assertIn('file: "model.onnx"', yaml_txt)
                self.assertNotIn("\r", yaml_txt)
                sums_txt = tf.extractfile("SHA256SUMS").read().decode("utf-8")
                self.assertNotIn("\r", sums_txt)
                self.assertIn("  policy.yaml", sums_txt)
                self.assertIn("  model.onnx", sums_txt)

    def test_package_release_rejects_wrong_elf_arch_and_emits_policy_tarballs(self) -> None:
        script = REPO_ROOT / "scripts" / "package_release.py"
        with tempfile.TemporaryDirectory() as td:
            td_path = pathlib.Path(td)
            x86_dir = td_path / "bin_x86"
            x86_dir.mkdir()
            x86_hdr = bytearray(64)
            x86_hdr[0:4] = b"\x7fELF"
            x86_hdr[4] = 2
            x86_hdr[5] = 1
            x86_hdr[18:20] = (62).to_bytes(2, "little")
            (x86_dir / "doso-brainstem").write_bytes(x86_hdr)
            (x86_dir / "doso-cli").write_bytes(x86_hdr)

            bad = subprocess.run(
                [
                    sys.executable,
                    str(script),
                    "--tag",
                    "v0.0.99",
                    "--bin-dir",
                    str(x86_dir),
                    "--out-dir",
                    str(td_path / "dist_bad"),
                    "--repo-root",
                    str(REPO_ROOT),
                ],
                capture_output=True,
                text=True,
            )
            self.assertNotEqual(bad.returncode, 0)
            self.assertIn("e_machine=62", bad.stderr + bad.stdout)

            arm_dir = td_path / "bin_arm"
            arm_dir.mkdir()
            arm_hdr = bytearray(64)
            arm_hdr[0:4] = b"\x7fELF"
            arm_hdr[4] = 2
            arm_hdr[5] = 1
            arm_hdr[18:20] = (183).to_bytes(2, "little")
            (arm_dir / "doso-brainstem").write_bytes(arm_hdr)
            (arm_dir / "doso-cli").write_bytes(arm_hdr)

            dist_dir = td_path / "dist_ok"
            res = subprocess.run(
                [
                    sys.executable,
                    str(script),
                    "--tag",
                    "v0.0.99",
                    "--bin-dir",
                    str(arm_dir),
                    "--out-dir",
                    str(dist_dir),
                    "--repo-root",
                    str(REPO_ROOT),
                    "--policy-packages",
                ],
                check=True,
                capture_output=True,
                text=True,
            )
            self.assertIn("ASSET_POLICY_FLAT_W5=", res.stdout)
            for fname in (
                "doso-brainstem-v0.0.99-linux-arm64.tar.gz",
                "doso-policy-flat_w5-v0.0.99.tar.gz",
                "doso-policy-stairs_cts_v39-v0.0.99.tar.gz",
                "doso-policy-height_th3f11-v0.0.99.tar.gz",
                "doso-policy-recovery_v89-v0.0.99.tar.gz",
            ):
                self.assertTrue((dist_dir / fname).is_file(), f"missing {fname}")
            sums = (dist_dir / "SHA256SUMS.txt").read_text(encoding="utf-8")
            self.assertIn("doso-policy-flat_w5-v0.0.99.tar.gz", sums)


if __name__ == "__main__":
    unittest.main()

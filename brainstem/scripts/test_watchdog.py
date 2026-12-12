#!/usr/bin/env python3
"""Unit tests for deploy/doso-brainstem-watchdog.sh OTA-in-progress mutex & LF integrity."""

from __future__ import annotations

import json
import os
import pathlib
import shutil
import stat
import subprocess
import sys
import tempfile
import time
import unittest


REPO_ROOT = pathlib.Path(__file__).resolve().parent.parent
WATCHDOG_SH = REPO_ROOT / "deploy" / "doso-brainstem-watchdog.sh"


def find_bash() -> tuple[str, str] | None:
    """Returns (bash_exe, path_mode) where path_mode is 'posix' | 'cygpath' | 'wslpath'."""
    if os.name != "nt":
        bash = shutil.which("bash")
        return (bash, "posix") if bash else None

    candidates: list[pathlib.Path] = []
    git_exe = shutil.which("git")
    if git_exe:
        git_root = pathlib.Path(git_exe).resolve().parent.parent
        candidates.extend(
            [
                git_root / "bin" / "bash.exe",
                git_root / "usr" / "bin" / "bash.exe",
            ]
        )
    candidates.extend(
        [
            pathlib.Path(r"C:\Program Files\Git\bin\bash.exe"),
            pathlib.Path(r"C:\Program Files\Git\usr\bin\bash.exe"),
            pathlib.Path(r"D:\Program Files\Git\bin\bash.exe"),
        ]
    )
    which_bash = shutil.which("bash")
    if which_bash:
        candidates.append(pathlib.Path(which_bash))

    seen: set[str] = set()
    for cand in candidates:
        key = str(cand).lower()
        if key in seen or not cand.is_file():
            continue
        seen.add(key)
        try:
            res = subprocess.run(
                [
                    str(cand),
                    "-c",
                    "if command -v cygpath >/dev/null 2>&1; then echo cygpath; elif command -v wslpath >/dev/null 2>&1; then echo wslpath; else echo posix; fi",
                ],
                capture_output=True,
                timeout=10,
            )
            if res.returncode == 0:
                mode = res.stdout.decode("utf-8", errors="ignore").strip()
                if mode in ("cygpath", "wslpath", "posix"):
                    return (str(cand), mode)
        except Exception:
            continue
    return None


def to_posix_path(path: pathlib.Path, bash_exe: str, mode: str) -> str:
    if mode == "cygpath":
        res = subprocess.run(
            [bash_exe, "-c", 'cygpath -u "$1"', "_", str(path)],
            capture_output=True,
            text=True,
            check=True,
        )
        return res.stdout.strip()
    if mode == "wslpath":
        res = subprocess.run(
            [bash_exe, "-c", 'wslpath -u "$1"', "_", str(path)],
            capture_output=True,
            text=True,
            check=True,
        )
        return res.stdout.strip()
    return str(path)


class TestBrainstemWatchdogOtaMutex(unittest.TestCase):
    def test_watchdog_script_has_pure_lf_and_valid_bash_syntax(self) -> None:
        raw = WATCHDOG_SH.read_bytes()
        self.assertNotIn(b"\r", raw, "doso-brainstem-watchdog.sh must use pure Unix LF")
        found = find_bash()
        self.assertIsNotNone(found, "bash must be available to syntax-check watchdog")
        assert found is not None
        bash, mode = found
        res = subprocess.run(
            [bash, "-n", to_posix_path(WATCHDOG_SH, bash, mode)],
            capture_output=True,
            text=True,
        )
        self.assertEqual(res.returncode, 0, f"bash -n failed: {res.stderr}")

    def test_watchdog_yields_on_active_ota_lock_and_proceeds_when_stale_or_future_skewed(self) -> None:
        found = find_bash()
        self.assertIsNotNone(found, "bash must be available")
        assert found is not None
        bash, mode = found

        with tempfile.TemporaryDirectory() as td:
            root = pathlib.Path(td)
            releases = root / "releases"
            v1 = releases / "1.0.0"
            v2 = releases / "1.1.0"
            for ver, d in (("1.0.0", v1), ("1.1.0", v2)):
                (d / "bin").mkdir(parents=True)
                (d / "version.txt").write_text(ver, encoding="utf-8")
                exe = d / "bin" / "doso-brainstem"
                exe.write_text("#!/bin/sh\nexit 0\n", encoding="utf-8")
                exe.chmod(exe.stat().st_mode | stat.S_IXUSR | stat.S_IXGRP | stat.S_IXOTH)

            current = root / "current"
            lkg = root / "last-known-good"
            state_file = root / "watchdog.state"
            lock_file = root / "ota-in-progress"

            # Create symlinks via bash (`MSYS=winsymlinks:nativestrict` fallback to default if unprivileged).
            v1_posix = to_posix_path(v1, bash, mode)
            v2_posix = to_posix_path(v2, bash, mode)
            cur_posix = to_posix_path(current, bash, mode)
            lkg_posix = to_posix_path(lkg, bash, mode)
            subprocess.run(
                [
                    bash,
                    "-c",
                    'ln -sfn "$1" "$2" && ln -sfn "$3" "$4"',
                    "_",
                    v2_posix,
                    cur_posix,
                    v1_posix,
                    lkg_posix,
                ],
                check=True,
            )

            # Ensure `python3` inside bash resolves to the active Python interpreter (avoids Windows Store stub).
            fake_bin = root / "bin_shim"
            fake_bin.mkdir()
            py_posix = to_posix_path(pathlib.Path(sys.executable), bash, mode)
            py3_shim = fake_bin / "python3"
            py3_shim.write_text(f'#!/usr/bin/env bash\nexec "{py_posix}" "$@"\n', encoding="utf-8", newline="\n")
            py3_shim.chmod(py3_shim.stat().st_mode | stat.S_IXUSR | stat.S_IXGRP | stat.S_IXOTH)

            base_env = os.environ.copy()
            shim_posix = to_posix_path(fake_bin, bash, mode)
            base_env["PATH"] = f"{shim_posix}:{base_env.get('PATH', '')}" if os.name != "nt" else f"{fake_bin};{base_env.get('PATH', '')}"
            base_env.update(
                {
                    "DOSO_BRAINSTEM_ROOT": to_posix_path(root, bash, mode),
                    "DOSO_BRAINSTEM_CURRENT_LINK": cur_posix,
                    "DOSO_BRAINSTEM_LKG_LINK": lkg_posix,
                    "DOSO_BRAINSTEM_RELEASES_DIR": to_posix_path(releases, bash, mode),
                    "DOSO_BRAINSTEM_HEALTH_URL": "http://127.0.0.1:1/unreachable",
                    "DOSO_BRAINSTEM_WATCHDOG_STATE": to_posix_path(state_file, bash, mode),
                    "DOSO_BRAINSTEM_WATCHDOG_MAX_FAILS": "1",
                    "DOSO_BRAINSTEM_WATCHDOG_SKIP_SYSTEMCTL": "1",
                    "DOSO_BRAINSTEM_WATCHDOG_ON_FAILURE": "1",
                    "DOSO_OTA_LOCK_FILE": to_posix_path(lock_file, bash, mode),
                    "DOSO_OTA_LOCK_STALE_SEC": "900",
                }
            )

            def run_watchdog(env_overrides: dict[str, str] | None = None) -> subprocess.CompletedProcess[str]:
                env = base_env.copy()
                if env_overrides:
                    env.update(env_overrides)
                return subprocess.run(
                    [bash, to_posix_path(WATCHDOG_SH, bash, mode)],
                    env=env,
                    capture_output=True,
                    text=True,
                )

            def current_target() -> str:
                r = subprocess.run(
                    [bash, "-c", 'readlink -f "$1"', "_", cur_posix],
                    capture_output=True,
                    text=True,
                    check=True,
                )
                return r.stdout.strip()

            v1_resolved = subprocess.run(
                [bash, "-c", 'readlink -f "$1"', "_", v1_posix],
                capture_output=True,
                text=True,
                check=True,
            ).stdout.strip()
            v2_resolved = subprocess.run(
                [bash, "-c", 'readlink -f "$1"', "_", v2_posix],
                capture_output=True,
                text=True,
                check=True,
            ).stdout.strip()

            # 1) Fresh OTA lock -> watchdog MUST yield (exit 0, no rollback, no state file written).
            now_ms = int(time.time() * 1000)
            lock_file.write_text(
                json.dumps(
                    {
                        "jobId": "job-ota-1",
                        "component": "brainstem",
                        "phase": "installing",
                        "startedAtMs": now_ms,
                    }
                ),
                encoding="utf-8",
            )
            res_active = run_watchdog()
            self.assertEqual(res_active.returncode, 0, res_active.stderr)
            self.assertIn("Yielding during active OTA", res_active.stderr)
            self.assertIn("jobId=job-ota-1", res_active.stderr)
            self.assertIn("component=brainstem", res_active.stderr)
            self.assertIn("phase=installing", res_active.stderr)
            self.assertFalse(state_file.exists(), "yielding must not pollute fail counter")
            self.assertEqual(
                (current / "version.txt").read_text(encoding="utf-8"),
                "1.1.0",
                "must not roll back while OTA lock is active",
            )
            if os.name != "nt":
                self.assertEqual(current_target(), v2_resolved)

            # 2) Future-skewed startedAtMs (> now + 60s) AND future-skewed mtime (> now + 60s) ->
            #    must be treated as stale rather than yielding forever!
            future_sec = time.time() + 3600
            lock_file.write_text(
                json.dumps(
                    {
                        "jobId": "job-future",
                        "component": "brainstem",
                        "phase": "rebooting",
                        "startedAtMs": int(future_sec * 1000),
                    }
                ),
                encoding="utf-8",
            )
            os.utime(lock_file, (future_sec, future_sec))
            res_future = run_watchdog()
            self.assertEqual(res_future.returncode, 0, res_future.stderr)
            self.assertIn("Ignoring stale OTA lockfile", res_future.stderr)
            self.assertIn("jobId=job-future", res_future.stderr)
            self.assertIn("auto-rolling back", res_future.stderr)
            self.assertTrue(state_file.exists(), "stale rollback must record state")
            if os.name != "nt":
                self.assertEqual(current_target(), v1_resolved)

            # Reset current back to v2 and clear state file for stale TTL test.
            subprocess.run(
                [bash, "-c", 'rm -rf "$2" && ln -sfn "$1" "$2"', "_", v2_posix, cur_posix],
                check=True,
            )
            if state_file.exists():
                state_file.unlink()

            # 3) Lock older than 900s -> stale -> watchdog rolls back to v1!
            old_ms = int((time.time() - 1200) * 1000)
            lock_file.write_text(
                json.dumps(
                    {
                        "jobId": "job-stale",
                        "component": "brainstem",
                        "phase": "health_checking",
                        "startedAtMs": old_ms,
                    }
                ),
                encoding="utf-8",
            )
            res_stale = run_watchdog()
            self.assertEqual(res_stale.returncode, 0, res_stale.stderr)
            self.assertIn("Ignoring stale OTA lockfile", res_stale.stderr)
            self.assertIn("jobId=job-stale", res_stale.stderr)
            self.assertIn("auto-rolling back", res_stale.stderr)
            if os.name != "nt":
                self.assertEqual(current_target(), v1_resolved, "stale lock (>900s) must allow rollback")


if __name__ == "__main__":
    unittest.main()

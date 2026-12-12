"""Offline stream test. Run on Linux with a matching ORT_DYLIB_PATH.

Usage: python3 lope12_shadow_golden.py PACKAGE [qemu-aarch64-static -L SYSROOT] BINARY
The fixture never contacts any robot or network service.
"""
import json
import math
import subprocess
import sys
import time
from pathlib import Path


def main():
    package = Path(sys.argv[1])
    steps = json.loads((package / "golden.json").read_text())["steps"]
    with subprocess.Popen([*sys.argv[2:], str(package)], text=True, stdin=subprocess.PIPE,
                          stdout=subprocess.PIPE) as worker:
        def submit(row):
            worker.stdin.write(json.dumps(row) + "\n")
            worker.stdin.flush()
            return json.loads(worker.stdout.readline())

        meta = json.loads(worker.stdout.readline())
        assert meta["kind"] == "ready" and meta["policy"]["golden_steps_checked"] == 4
        start_us = time.monotonic_ns() // 1000 - 85000
        def obs(step, t_us):
            return dict(q_rad=step["q"][:12], dq_rad_s=step["dq"][:12],
                        gyro_rad_s=step["gyro_rad_s"], gravity_body=step["projected_gravity"],
                        imu_age_ms=1, joint_age_ms=[1]*12, t_us=t_us)

        for i, step in enumerate(steps):
            s = obs(step, start_us + 20000*i)
            out = submit(s)
            assert out["kind"] == "shadow" and out["policy_step"], out
            assert out["history_reset"] == (i == 0)
            for j in range(12):
                target = step["expected_decoded_target"][j]
                assert math.isclose(out["target_rad"][j], target, abs_tol=1e-4)
                calf = j%3 == 2
                pd = (60 if calf else 40)*(target-s["q_rad"][j]) - (1.5 if calf else 0.8)*s["dq_rad_s"][j]
                cap = 17.0 if calf else 14.5
                assert math.isclose(out["torque_joint_nm"][j], max(-cap,min(cap,pd)), abs_tol=0.006)

        s = obs(steps[0], start_us+65000)
        out = submit(s)
        assert out["kind"] == "shadow" and not out["policy_step"], out
        s["joint_age_ms"][11] = 400
        s["t_us"] += 1000
        out = submit(s)
        assert out["kind"] == "skip" and "target_rad" not in out, out
        s = obs(steps[0], time.monotonic_ns() // 1000)
        out = submit(s)
        assert out["kind"] == "shadow" and out["history_reset"]
        assert submit({"skip":"missing feedback"})["kind"] == "skip"
        assert submit({"q_rad":[0]*12})["kind"] == "skip"
        worker.stdin.close()
        assert worker.wait(timeout=3) == 0
    print("PASS: 4 real ONNX golden frames, 48 capped torques, held target, gap/reset, malformed input")


if __name__ == "__main__":
    main()

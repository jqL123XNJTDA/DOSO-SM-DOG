#!/usr/bin/env python3
"""Boot self-check voice announcement over local Xiaozhi ESP32 bridge (:8780)."""
import json
import sys
import time
import urllib.request

BRAINSTEM_HEALTH = "http://127.0.0.1:5054/health"
VOICE_HEALTH = "http://127.0.0.1:8780/health"
VOICE_SPEAK = "http://127.0.0.1:8780/api/speak_text"


def get_json(url: str, timeout: float = 2.0):
    with urllib.request.urlopen(url, timeout=timeout) as resp:
        return json.loads(resp.read().decode("utf-8"))


def post_json(url: str, payload: dict, timeout: float = 15.0):
    data = json.dumps(payload).encode("utf-8")
    req = urllib.request.Request(
        url, data=data, headers={"Content-Type": "application/json"}, method="POST"
    )
    with urllib.request.urlopen(req, timeout=timeout) as resp:
        return json.loads(resp.read().decode("utf-8"))


def main():
    deadline = time.monotonic() + 90.0
    b_health = None
    v_ready = False
    while time.monotonic() < deadline:
        try:
            bh = get_json(BRAINSTEM_HEALTH)
            if bh.get("brainstem_ready") and bh.get("ok"):
                b_health = bh
        except Exception:
            pass
        try:
            vh = get_json(VOICE_HEALTH)
            if vh.get("ok") and (vh.get("usb_connected") or vh.get("devices", 0) > 0):
                v_ready = True
        except Exception:
            pass
        if b_health is not None and v_ready:
            break
        time.sleep(1.0)

    if not v_ready:
        print("doso-boot-announce: voice service/board not ready within 90s", file=sys.stderr)
        return 0

    time.sleep(1.0)
    if b_health is None:
        text = "主控服务启动超时，请检查状态"
    elif b_health.get("online_mask") == 65535 and b_health.get("imu_fresh"):
        text = "开机自检已完成，系统已就绪"
    else:
        text = "开机自检异常，请检查关节或传感器"

    try:
        res = post_json(VOICE_SPEAK, {"text": text})
        print(f"doso-boot-announce: spoke '{text}' -> {res}")
    except Exception as exc:
        print(f"doso-boot-announce: speak failed: {exc}", file=sys.stderr)
    return 0


if __name__ == "__main__":
    sys.exit(main())

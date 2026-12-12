"""RK3588 legacy setup/guard integration. No CAN sockets; only link management."""
import argparse
import os
import re
import subprocess
from pathlib import Path

ROOT = Path("/sys/bus/spi/devices")
RUNTIME = Path("/run/brainstem-can.env")
ACTIVE = ("spi1.1", "spi4.0", "spi4.1")
DISABLED = "spi1.0"


def device(spi, optional=False):
    entries = list((ROOT / spi / "net").glob("*"))
    if not entries and optional:
        return None
    if len(entries) != 1 or not re.fullmatch(r"can[0-9]+", entries[0].name):
        raise RuntimeError("cannot identify " + spi)
    return entries[0].name


def main():
    p = argparse.ArgumentParser()
    p.add_argument("mode", choices=["publish", "boot", "stop", "down-disabled"])
    mode = p.parse_args().mode
    active = [device(spi) for spi in ACTIVE]
    bad = device(DISABLED, True)
    if len(set(active)) != 3 or bad in active:
        raise RuntimeError("ambiguous V67 wiring")
    def ip(*args):
        subprocess.run(["ip", "link", "set", "dev", *args], check=True, timeout=6)
    if mode in ("boot", "publish"):
        tmp = RUNTIME.with_suffix(".v67.tmp")
        tmp.write_text("BRAINSTEM_CAN_INTERFACES=" + ",".join(active) + "\n")
        os.replace(str(tmp), str(RUNTIME))
    if mode in ("boot", "down-disabled") and bad:
        ip(bad, "down")
    if mode == "boot":
        for name in active:
            if int((Path("/sys/class/net") / name / "flags").read_text(), 16) & 1:
                continue
            ip(name, "mtu", "16")
            ip(name, "type", "can", "bitrate", "1000000", "sample-point", "0.75",
               "restart-ms", "20", "loopback", "off", "fd", "off")
            ip(name, "txqueuelen", "1000")
            ip(name, "up")
    if mode == "stop":
        for name in active:
            ip(name, "down")


if __name__ == "__main__":
    main()

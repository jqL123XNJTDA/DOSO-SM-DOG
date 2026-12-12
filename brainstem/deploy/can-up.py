#!/usr/bin/env python3
"""Bring up or verify 4-channel 1 Mbps SocketCAN links (can0..can3) without transmitting CAN frames."""

import argparse
import json
import os
from pathlib import Path
import subprocess
import time

DEFAULT_IFACES = ("can0", "can1", "can2", "can3")
IP = "/usr/sbin/ip"
V67_SPI_ROUTES = ("spi1.1", "spi1.1", "spi4.0", "spi4.1")


def v67_net_names(routes, root=Path("/sys/bus/spi/devices")):
    if tuple(routes) != V67_SPI_ROUTES:
        raise ValueError("V67 requires spi1.1,spi1.1,spi4.0,spi4.1; CAN1 is disabled")
    names = []
    for spi in dict.fromkeys(routes):
        net = list((root / spi / "net").iterdir())
        if len(net) != 1 or net[0].name in names:
            raise RuntimeError(f"{spi}: expected one unambiguous SocketCAN interface")
        names.append(net[0].name)
    return tuple(names)


def parse_usb_routes(raw: str) -> dict[str, str]:
    routes: dict[str, str] = {}
    for item in raw.split(","):
        item = item.strip()
        if not item:
            continue
        if "=" not in item:
            raise ValueError(f"Invalid route entry '{item}', expected canX=usb-path")
        k, v = item.split("=", 1)
        routes[k.strip()] = v.strip()
    return routes


def inspect_and_plan(ifaces: tuple[str, ...], strict_routes: dict[str, str]) -> list[list[str]]:
    # Query only configured interfaces: the damaged V67 CAN1 must remain untouched.
    links = [entry for name in ifaces for entry in json.loads(subprocess.check_output(
        [IP, "-details", "-json", "link", "show", "dev", name], text=True))]
    indexed = {link["ifname"]: link for link in links}
    commands: list[list[str]] = []
    for name in ifaces:
        if name not in indexed:
            raise RuntimeError(f"{name}: CAN interface not found")
        if name in strict_routes:
            dev_path = str(Path(f"/sys/class/net/{name}/device").resolve(strict=True))
            usb_id = Path(dev_path).name.split(":")[0]
            if usb_id != strict_routes[name]:
                raise RuntimeError(f"{name}: USB topology mismatch ({usb_id} != {strict_routes[name]})")
        link = indexed[name]
        if link.get("linkinfo", {}).get("info_kind") != "can":
            raise RuntimeError(f"{name}: not a SocketCAN link")
        if "UP" in link.get("flags", []):
            bitrate = link["linkinfo"].get("info_data", {}).get("bittiming", {}).get("bitrate")
            if bitrate != 1000000:
                raise RuntimeError(f"{name}: already UP at unexpected bitrate {bitrate} (expected 1000000)")
        else:
            commands.extend([
                [IP, "link", "set", "dev", name, "type", "can", "bitrate", "1000000"],
                [IP, "link", "set", "dev", name, "up"],
            ])
    return commands


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--check", action="store_true", help="Read-only: fail if any link is DOWN or != 1 Mbps")
    parser.add_argument("--ifaces", default=os.environ.get("DOSO_CAN_IFACES", "can0,can1,can2,can3"), help="Comma-separated CAN interfaces")
    parser.add_argument(
        "--strict-usb",
        default=os.environ.get("DOSO_CAN_USB_ROUTES", ""),
        help="Optional USB parent topology check, e.g. can0=1-1.1,can1=1-2.1,can2=1-1.2,can3=1-1.3",
    )
    parser.add_argument("--wait-sec", type=float, default=30.0, help="Device wait timeout when bringing up")
    args = parser.parse_args()

    ifaces = tuple(s.strip() for s in args.ifaces.split(",") if s.strip())
    strict_routes = parse_usb_routes(args.strict_usb)
    imu_port = os.environ.get("DOSO_IMU_PORT") or os.environ.get("THUNDER_IMU_PORT")

    v67 = os.environ.get("DOSO_ROBOT_LAYOUT") == "lope12"
    if v67 and ifaces != V67_SPI_ROUTES:
        raise ValueError("Incorrect V67 route configuration; CAN1 is disabled")
    required = ([Path("/sys/bus/spi/devices") / spi / "net" for spi in dict.fromkeys(ifaces)]
                if v67 else [Path(f"/sys/class/net/{name}/device") for name in ifaces])
    if imu_port:
        required.append(Path(imu_port))

    deadline = time.monotonic() + (0.0 if args.check else args.wait_sec)
    while missing := [str(p) for p in required if not p.exists()]:
        if time.monotonic() >= deadline:
            raise RuntimeError(f"Hardware devices unavailable: {', '.join(missing)}")
        time.sleep(0.2)

    if v67:
        ifaces = v67_net_names(ifaces)
    commands = inspect_and_plan(ifaces, strict_routes)
    if args.check and commands:
        raise RuntimeError("One or more CAN links are DOWN; --check will not modify interfaces")
    for cmd in commands:
        subprocess.run(cmd, check=True, timeout=5)
    if inspect_and_plan(ifaces, strict_routes):
        raise RuntimeError("CAN links did not transition to UP @ 1 Mbps")

    print(
        json.dumps(
            {
                "check_only": args.check,
                "ifaces": list(ifaces),
                "all_up_1mbps": True,
                "commands_executed": len(commands),
            }
        )
    )


if __name__ == "__main__":
    main()

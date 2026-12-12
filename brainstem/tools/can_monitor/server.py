"""LAN-only read-only RobStride 02 motor presence dashboard, Python 3.8+."""
import argparse
import errno
import json
import math
import select
import socket
import struct
import subprocess
import threading
import time
from concurrent.futures import ThreadPoolExecutor
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
from imu import Imu
from calibration import Calibration
from model_static import serve_model

# Each leg gets its own dashboard card. Both front legs share physical CAN6.
PORTS = (("FL", "spi1.1", "CAN 6", (4, 5, 6)),
         ("FR", "spi1.1", "CAN 6", (1, 2, 3)),
         ("RR", "spi4.0", "CAN 2", (1, 2, 3)),
         ("RL", "spi4.1", "CAN 3", (1, 2, 3)))
BUS_IDS = {bus: tuple(sorted({mid for _, spi, _, ids in PORTS if spi == bus for mid in ids}))
           for bus in dict.fromkeys(spi for _, spi, _, _ in PORTS if spi)}
IDS = frozenset(mid for ids in BUS_IDS.values() for mid in ids)
FRAME = struct.Struct("=IB3x8s")
READ_VBUS = bytes.fromhex("1c70000000000000")
READ_POS = bytes.fromhex("1970000000000000")
EXPIRY = 3.0
LEASE = 8.0
PAGE = Path(__file__).with_name("index.html")


def query(mid, key=READ_VBUS):
    if mid not in IDS or key not in (READ_VBUS, READ_POS):
        raise ValueError("unsupported telemetry request")
    return FRAME.pack(0x9100FF00 | mid, 8, key)


def response_id(mid):
    return 0x910000FF | (mid << 8)


def decode(raw, mid, key=READ_VBUS):
    if len(raw) != FRAME.size:
        return None
    addr, size, payload = FRAME.unpack(raw)
    if key not in (READ_VBUS, READ_POS) or addr != response_id(mid) or size != 8 or payload[:4] != key[:4]:
        return None
    value = struct.unpack_from("<f", payload, 4)[0]
    if not math.isfinite(value):
        return None
    if key == READ_POS:
        return value
    return round(value, 2) if 0 <= value <= 100 else None


def sample(iface, ids, keys):
    values = {key:{} for key in keys}
    with socket.socket(socket.AF_CAN, socket.SOCK_RAW, socket.CAN_RAW) as sock:
        # Match EFF, RTR and all 29 address bits. CAN_ERR_FLAG in a Linux
        # receive mask selects the error-frame subscription, not ordinary data.
        filters = b"".join(struct.pack("=II", response_id(mid), 0xdfffffff) for mid in ids)
        sock.setsockopt(socket.SOL_CAN_RAW, socket.CAN_RAW_FILTER, filters)
        sock.bind((iface,))
        sock.setblocking(False)
        for key in keys:
            # One directed read for each motor on this bus. Replies may arrive in any order.
            for mid in ids:
                sock.send(query(mid, key))
            until = time.monotonic() + 0.08
            while True:
                left = until - time.monotonic()
                if left <= 0 or not select.select([sock], [], [], left)[0]:
                    break
                raw = sock.recv(FRAME.size)
                for mid in ids:
                    v = decode(raw, mid, key)
                    if v is not None:
                        values[key][mid] = (time.monotonic(), v)
                        break
                if len(values[key]) == len(ids):
                    break
    return values


def read_active_links(spi_root=Path("/sys/bus/spi/devices")):
    """Look up only the configured SPI devices. CAN1 must not be inspected."""
    links = {}
    for spi in BUS_IDS:
        try:
            names = [entry.name for entry in (spi_root / spi / "net").iterdir()
                     if entry.name.startswith("can") and entry.name[3:].isdigit()]
        except FileNotFoundError:
            continue
        except OSError:
            links[spi] = None
            continue
        if not names:
            continue
        links[spi] = None  # Identified in sysfs, but status unavailable.
        if len(names) != 1:
            continue
        name = names[0]
        try:
            rows = json.loads(subprocess.check_output(
                ["ip", "-j", "-d", "link", "show", "dev", name], timeout=.5))
            if (isinstance(rows, list) and len(rows) == 1 and isinstance(rows[0], dict)
                    and rows[0].get("ifname") == name and rows[0].get("parentdev") == spi):
                links[spi] = rows[0]
        except (OSError, ValueError, subprocess.SubprocessError):
            pass
    return links


def link_state(row):
    data = row.get("linkinfo", {}).get("info_data", {})
    state = data.get("state", "UNKNOWN")
    if "UP" not in row.get("flags", []):
        return "STOPPED"
    if state != "ERROR-ACTIVE":
        return state
    if data.get("berr_counter", {}).get("tx", 0) >= 96:
        return "ERROR-WARNING"
    if data.get("bittiming", {}).get("bitrate") != 1000000:
        return "BITRATE"
    return "READY"


class Monitor:
    def __init__(self):
        self.lock = threading.Lock()
        self.wake = threading.Event()
        self.want_until = 0
        self.pose_until = 0
        self.seq = 0
        self.updated = None
        self.buses = {}
        self.imu = Imu()

    def snapshot(self, pose=False):
        with self.lock:
            now = time.monotonic()
            self.want_until = now + LEASE
            if pose:
                self.pose_until = self.want_until
            self.wake.set()
            fresh = self.updated is not None and now - self.updated < EXPIRY
            buses = []
            for leg, spi, label, ids in PORTS:
                b = self.buses.get(spi, {})
                state = b.get("state", "WAIT") if fresh else "WAIT"
                if spi is None:
                    state = "DISCONNECTED"
                motors = []
                for mid in ids:
                    seen, v = b.get("seen", {}).get(mid, (None, None))
                    age = None if seen is None else max(0, now - seen)
                    status = "disconnected" if spi is None else "unknown"
                    if state == "READY":
                        if age is not None and age < EXPIRY:
                            status = "online"
                        elif now - b["start"] >= EXPIRY:
                            status = "offline"
                        else:
                            status = "waiting"
                    pos_time, pos = b.get("angles", {}).get(mid, (None, None))
                    valid = state == "READY" and pos_time is not None and now-pos_time < .65
                    motors.append(dict(id=mid, status=status, age_s=round(age, 1) if age is not None and fresh else None,
                                       voltage=v if status == "online" else None, motor_rad=pos if valid else None,
                                       position_age_ms=round((now-pos_time)*1000) if valid else None))
                buses.append(dict(leg=leg, spi=spi, port=label, iface=b.get("iface"), state=state, motors=motors))
            return dict(sequence=self.seq, fresh=fresh, buses=buses, timeout_s=EXPIRY, imu=self.imu.snapshot())

    def run(self):
        cooldown = {}
        next_link = next_voltage = 0
        links = None
        with ThreadPoolExecutor(max_workers=4) as pool:
            while True:
                with self.lock:
                    active = time.monotonic() < self.want_until
                    pose = time.monotonic() < self.pose_until
                    if not active:
                        self.buses.clear()
                        self.updated = None
                        self.wake.clear()
                if not active:
                    self.wake.wait()
                    continue
                start = time.monotonic()
                if start >= next_link:
                    next_link = start + .8
                    links = read_active_links()
                keys = [READ_POS] if pose else []
                if not pose or start >= next_voltage:
                    keys.append(READ_VBUS)
                    next_voltage = start + 1
                batch = {}
                for spi, ids in BUS_IDS.items():
                    row = (links or {}).get(spi) or {}
                    state = link_state(row) if row else ("LINK-ERROR" if links is None or spi in links else "MISSING")
                    iface = row.get("ifname")
                    if state not in ("READY", "MISSING"):
                        cooldown[spi] = start + 5
                    if state == "READY" and start < cooldown.get(spi, 0):
                        state = "RECOVERING"
                    job = pool.submit(sample, iface, ids, keys) if state == "READY" else None
                    batch[spi] = [iface, state, job, row.get("ifindex")]
                for spi, (iface, state, job, ifindex) in batch.items():
                    values = {}
                    if job is not None:
                        try:
                            values = job.result()
                        except OSError:
                            state = "IO-ERROR"
                            cooldown[spi] = start + 5
                    with self.lock:
                        old = self.buses.get(spi, {})
                        if state != "READY" or old.get("state") != "READY" or old.get("ifindex") != ifindex:
                            old = dict(start=start, seen={}, angles={})
                        old.update(iface=iface, state=state, ifindex=ifindex)
                        old["seen"].update(values.get(READ_VBUS, {}))
                        old["angles"].update(values.get(READ_POS, {}))
                        self.buses[spi] = old
                with self.lock:
                    self.updated = time.monotonic()
                    self.seq += 1
                time.sleep(max(0.01, (.14 if pose else 1) + start - time.monotonic()))


class Handler(BaseHTTPRequestHandler):
    def do_GET(self):
        path = self.path.split("?")[0]
        if serve_model(self, path):
            return
        if path == "/":
            data, mime = PAGE.read_bytes(), "text/html; charset=utf-8"
        elif path == "/api/imu":
            data = json.dumps(self.server.monitor.imu.snapshot(), allow_nan=False).encode()
            mime = "application/json"
        elif path == "/api/calibration":
            data = json.dumps(self.server.calibration.snapshot(), allow_nan=False).encode()
            mime = "application/json"
        elif path in ("/pose", "/pose/"):
            data, mime = PAGE.with_name("pose.html").read_bytes(), "text/html; charset=utf-8"
        elif path in ("/api/status", "/api/pose"):
            data = json.dumps(self.server.monitor.snapshot(path == "/api/pose"), allow_nan=False).encode()
            mime = "application/json"
        else:
            return self.send_error(404)
        self.send_response(200)
        self.send_header("Content-Type", mime)
        self.send_header("Content-Length", str(len(data)))
        self.send_header("Cache-Control", "no-store")
        self.send_header("X-Content-Type-Options", "nosniff")
        self.end_headers()
        try:
            self.wfile.write(data)
        except (ConnectionError, TimeoutError):
            pass

    def log_message(self, fmt, *args):
        pass


def open_listener(address):
    waiting = False
    while True:
        try:
            return ThreadingHTTPServer(address, Handler)
        except OSError as exc:
            if exc.errno != errno.EADDRNOTAVAIL:
                raise
            if not waiting:
                print("Waiting for configured LAN address %s" % address[0], flush=True)
                waiting = True
            time.sleep(1)

def configure_collectors(server, force_shared=False, marker=Path("/etc/doso-v67-control/calibration.json"), cache=None):
    """Select one data owner before starting any background reader. Never fail over to a device."""
    try:
        marker.lstat()
        shared = True
    except FileNotFoundError:
        shared = force_shared
    except OSError:
        shared = True  # In particular, DynamicUser may not traverse the private configuration dir.
    if shared:
        try:
            from monitor_cache import Reader, CACHE  # Installed flat legacy dashboard bundle.
        except ModuleNotFoundError as exc:
            if exc.name != "monitor_cache":
                raise
            import sys
            sys.path.insert(0, str(Path(__file__).absolute().parent.parent))
            from v67_control.monitor_cache import Reader, CACHE  # Repository checkout.
        server.monitor = Reader(PORTS, path=CACHE if cache is None else cache)
        server.calibration = server.monitor.calibration
        return "v67_control"
    server.monitor = Monitor()
    server.calibration = Calibration(PORTS)
    threading.Thread(target=server.calibration.run, daemon=True).start()
    threading.Thread(target=server.monitor.run, daemon=True).start()
    threading.Thread(target=server.monitor.imu.run, daemon=True).start()
    return "legacy"


if __name__ == "__main__":
    p = argparse.ArgumentParser()
    p.add_argument("--bind", default="127.0.0.1")
    p.add_argument("--port", type=int, default=8092)
    p.add_argument("--shared-only", action="store_true", help="read telemetry cache only, including on cache failure")
    args = p.parse_args()
    server = open_listener((args.bind, args.port))
    print("Dashboard source: "+configure_collectors(server,args.shared_only),flush=True)
    server.serve_forever()

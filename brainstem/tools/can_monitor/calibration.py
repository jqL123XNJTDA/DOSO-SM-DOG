"""Passively observe RS02 mechPos replies to the existing board telemetry reader."""
import math
import select
import socket
import struct
import threading
import time
from pathlib import Path


SPI_ROOT = Path("/sys/bus/spi/devices")
PHYSICAL = {"spi1.1": "CAN 6", "spi4.0": "CAN 2", "spi4.1": "CAN 3"}
JOINTS = ("hip", "thigh", "calf")
TTL = 1.0
LEASE = 8.0
FRAME = struct.Struct("=IB3x8s")
TIMESPEC = struct.Struct("=qq")  # Linux SO_TIMESTAMPNS_NEW uses two signed 64-bit integers.
STAMP = getattr(socket, "SO_TIMESTAMPNS_NEW", 64)
MASK = 0xDFFFFFFF  # Match extended data frames. The Linux error-frame filter is separate.


def reply_id(mid):
    return 0x910000FD | (mid << 8)


def decode(raw, ids):
    if len(raw) != FRAME.size:
        return None
    address, dlc, data = FRAME.unpack(raw)
    mid = (address >> 8) & 255
    if mid not in ids or address != reply_id(mid) or dlc != 8 or data[:4] != b"\x19\x70\0\0":
        return None
    angle, = struct.unpack_from("<f", data, 4)
    return (mid, angle) if math.isfinite(angle) else None


def device(spi, root=SPI_ROOT):
    if spi not in PHYSICAL:
        return None
    try:
        entries = [p for p in (root / spi / "net").iterdir()
                   if p.name.startswith("can") and p.name[3:].isdigit()]
        if len(entries) == 1:
            p = entries[0]
            return p.name, int((p / "ifindex").read_text())
    except (OSError, ValueError):
        pass
    return None


def listen(name, ids):
    sock = socket.socket(socket.AF_CAN, socket.SOCK_RAW, socket.CAN_RAW)
    try:
        filters = b"".join(struct.pack("=II", reply_id(mid), MASK) for mid in sorted(ids))
        sock.setsockopt(socket.SOL_CAN_RAW, socket.CAN_RAW_FILTER, filters)
        sock.setsockopt(socket.SOL_SOCKET, STAMP, 1)
        sock.bind((name,))
        sock.setblocking(False)
        return sock
    except BaseException:
        sock.close()
        raise


def received_at(controls, wall_ns, mono):
    # Age at socket reception, not when the process happened to drain its queue.
    for kind, code, data in controls:
        if (kind, code) == (socket.SOL_SOCKET, STAMP) and len(data) == TIMESPEC.size:
            sec, ns = TIMESPEC.unpack(data)
            if sec < 0 or not 0 <= ns < 1000000000:
                return None
            age_ns = wall_ns - (sec * 1000000000 + ns)
            if 0 <= age_ns < 1000000000:
                return mono - age_ns / 1000000000
    return None


class Calibration:
    def __init__(self, ports):
        self.rows, self.ids = [], {}
        for leg, spi, port, ids in ports:
            if spi not in PHYSICAL or port != PHYSICAL[spi] or len(ids) != 3:
                raise ValueError("Unexpected calibration port")
            for joint, mid in zip(JOINTS, ids):
                bus = self.ids.setdefault(spi, set())
                if mid in bus or not 1 <= mid <= 6:
                    raise ValueError("Unexpected or duplicate motor ID")
                bus.add(mid)
                self.rows.append((leg, spi, port, joint, mid))
        self.cv = threading.Condition()
        self.until = 0
        self.seq = 0
        self.samples, self.started, self.handles = {}, {}, {}

    def snapshot(self):
        with self.cv:
            now = time.monotonic()
            self.until = now + LEASE
            self.cv.notify()
            rows = []
            for leg, spi, port, joint, mid in self.rows:
                start = self.started.get(spi, now)
                item = self.samples.get((spi, mid))
                age = max(0, now - item[0]) if item else None
                if start is None:
                    state = "unavailable"
                elif age is not None and age < TTL:
                    state = "online"
                elif item is not None or now - start >= TTL:
                    state = "stale"
                else:
                    state = "waiting"
                rows.append(dict(leg=leg, spi=spi, port=port, id=mid, joint=joint, state=state,
                                 age_ms=int(age*1000) if age is not None else None,
                                 frame_seq=item[2] if state == "online" else None,
                                 raw_rad=item[1] if state == "online" else None))
            return dict(joints=rows, ttl_ms=int(TTL*1000))

    def _drop(self, spi):
        h = self.handles.pop(spi, None)
        if h is not None:
            h[1].close()
        with self.cv:
            self.started[spi] = None
            for mid in self.ids[spi]:
                self.samples.pop((spi, mid), None)

    def _check_devices(self):
        for spi, ids in self.ids.items():
            key = device(spi)
            if key is not None and spi in self.handles and self.handles[spi][0] == key:
                continue
            self._drop(spi)
            if key is not None:
                try:
                    sock = listen(key[0], ids)
                except OSError:
                    continue
                if device(spi) != key:
                    sock.close()
                    continue
                self.handles[spi] = key, sock
                with self.cv:
                    self.started[spi] = time.monotonic()

    def _drain(self, spi, sock):
        for _ in range(96):  # Bound a turn even when another bus is saturated.
            try:
                raw, controls, flags, _ = sock.recvmsg(FRAME.size, socket.CMSG_SPACE(TIMESPEC.size))
            except BlockingIOError:
                return
            except OSError:
                self._drop(spi)
                return
            if flags & (socket.MSG_CTRUNC | socket.MSG_TRUNC):
                continue
            decoded = decode(raw, self.ids[spi])
            if decoded is None:
                continue
            ts = received_at(controls, time.time_ns(), time.monotonic())
            if ts is None:
                continue
            mid, angle = decoded
            with self.cv:
                self.seq += 1
                self.samples[spi, mid] = ts, angle, self.seq

    def run(self):
        next_check = 0
        while True:
            with self.cv:
                if time.monotonic() >= self.until:
                    for spi in list(self.handles):
                        self._drop(spi)
                    self.started.clear()
                    while time.monotonic() >= self.until:
                        self.cv.wait()
                    next_check = 0
            if time.monotonic() >= next_check:
                self._check_devices()
                next_check = time.monotonic() + 1
            receivers = {h[1]: spi for spi,h in self.handles.items()}
            if not receivers:
                time.sleep(.15)
                continue
            try:
                ready = select.select(list(receivers), [], [], .15)[0]
            except OSError:
                for spi in list(self.handles):
                    self._drop(spi)
                continue
            for sock in ready:
                self._drain(receivers[sock], sock)

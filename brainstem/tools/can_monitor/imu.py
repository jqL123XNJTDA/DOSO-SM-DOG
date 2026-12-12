"""Read external HI91 samples from the board telemetry service's local cache."""
import http.client
import json
import math
import os
import threading
import time

DEVICE = ("/dev/serial/by-id/usb-Silicon_Labs_CP2102N_USB_to_UART_Bridge_Controller_"
          "ea03b35b2e7df111b0de027b9507fdd7-if00-port0")
SOURCE = "board_telemetry"
EXPIRY = 1.0
LEASE = 8.0
POLL = 0.10
LIMIT = 128 * 1024


class SampleError(ValueError):
    pass


def read_state():
    # Fixed loopback destination, fixed GET path, no redirects or proxy.
    conn = http.client.HTTPConnection("127.0.0.1", 8766, timeout=.45)
    try:
        conn.request("GET", "/api/state")
        resp = conn.getresponse()
        if resp.status != 200:
            raise OSError("board telemetry HTTP %s" % resp.status)
        data = resp.read(LIMIT + 1)
        if len(data) > LIMIT:
            raise ValueError("telemetry response too large")
        return json.loads(data)["imu"]
    finally:
        conn.close()


def number(v):
    if type(v) not in (int, float) or not math.isfinite(v):
        raise SampleError("invalid")
    return v


def vector(row, key, size):
    v = row.get(key)
    if not isinstance(v, list) or len(v) != size:
        raise SampleError("invalid")
    return [number(x) for x in v]


def parse(row, now):
    if not os.path.exists(DEVICE):
        raise SampleError("missing")
    if not isinstance(row, dict):
        raise SampleError("invalid")
    if row.get("online") is not True:
        raise SampleError("no_data")
    port = row.get("port")
    if not isinstance(port, str) or not port.startswith("/dev/") or os.path.realpath(port) != os.path.realpath(DEVICE):
        raise SampleError("wrong_device")
    ts = number(row.get("last_seen"))
    age = now - ts
    if age < 0 or ts <= 0:
        raise SampleError("invalid")
    if age >= EXPIRY:
        raise SampleError("no_data")
    quat = vector(row, "quat", 4)
    norm = math.hypot(*quat)
    if not .9 <= norm <= 1.1:
        raise SampleError("invalid")
    w, x, y, z = q = [v / norm for v in quat]
    rpy = [math.atan2(2*(w*x+y*z), 1-2*(x*x+y*y)),
           math.asin(max(-1., min(1., 2*(w*y-z*x)))),
           math.atan2(2*(w*z+x*y), 1-2*(y*y+z*z))]
    sample = dict(quat_wxyz=q, rpy_deg=list(map(math.degrees, rpy)),
                  gyro_dps=[number(math.degrees(v)) for v in vector(row, "gyro_rad_s", 3)],
                  accel_g=vector(row, "acc_g", 3))
    hz = number(row.get("hz"))
    if hz < 0:
        raise SampleError("invalid")
    return ts, age, sample, hz or None, port


class Imu:
    def __init__(self):
        self.cv = threading.Condition()
        self.until = 0
        self.state = "waiting"
        self.ts = self.seen = self.sample = self.rate = self.port = None

    def clear(self, state):
        # Keep the last timestamp and its monotonic origin across failures. A
        # later repeat of the same upstream sample cannot extend its lifetime.
        self.state, self.sample, self.port, self.rate = state, None, None, None

    def snapshot(self):
        with self.cv:
            now = time.monotonic()
            self.until = now + LEASE
            self.cv.notify()
            age = None if self.seen is None else max(0., now - self.seen)
            state = self.state
            if state == "online" and age >= EXPIRY:
                state = "no_data"
            online = state == "online"
            return dict(state=state, source=SOURCE, port=self.port, baud=115200,
                        frame_ts=self.ts if online else None,
                        age_ms=round(age*1000) if online else None,
                        hz=self.rate if online else None, sample=self.sample if online else None)

    def refresh(self):
        # All blocking I/O, including device identity lookup, is outside cv.
        try:
            row = read_state()
            ts, age, sample, rate, port = parse(row, time.time())
            seen = time.monotonic() - age
            with self.cv:
                if self.ts is not None:
                    if ts < self.ts:
                        self.clear("no_data")
                        return
                    if ts == self.ts:
                        seen = min(self.seen, seen)
                self.ts, self.seen = ts, seen
                self.state, self.sample, self.port, self.rate = "online", sample, port, rate
        except SampleError as exc:
            with self.cv:
                self.clear(str(exc))
        except (OSError, http.client.HTTPException, ValueError, TypeError, KeyError, OverflowError):
            with self.cv:
                self.clear("source_error")

    def run(self):
        while True:
            with self.cv:
                while time.monotonic() >= self.until:
                    self.clear("waiting")
                    self.cv.wait()
            self.refresh()
            time.sleep(POLL)

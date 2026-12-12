"""External V67 HI91 observation source, Python 3.8+ on RK3588 Linux.

Only loopback GET is used when board_telemetry is running. Direct capture is
limited to the verified external USB adapter and requires exclusive ownership.
The data are in the sensor frame; mounting alignment is a separate assumption.
"""
import binascii
import fcntl
import http.client
import json
import math
import os
from pathlib import Path
import select
import stat
import struct
import termios
import threading
import time


SERIAL = "ea03b35b2e7df111b0de027b9507fdd7"
DEVICE = ("/dev/serial/by-id/usb-Silicon_Labs_CP2102N_USB_to_UART_Bridge_Controller_"
          + SERIAL + "-if00-port0")
FRESH = 0.20
OWNER_CHECK_S = 1.
OWNER_SCAN_BUDGET_S = 1.
# A late UART reader cannot distinguish accumulated bytes from new arrivals.
# Drop this backlog (no writes/flushing), then re-anchor on advancing HI91 ticks.
MAX_RX_GAP_S = .050


def _device():
    if not os.path.islink(DEVICE):
        raise OSError("external IMU by-id is absent")
    path = Path(DEVICE).resolve(strict=True)
    tty = Path("/sys/class/tty") / path.name / "device"
    for usb in tty.resolve(strict=True).parents:
        if (usb / "idVendor").is_file() and (usb / "serial").is_file():
            if ((usb / "idVendor").read_text().strip().lower() == "10c4" and
                    (usb / "serial").read_text().strip().lower() == SERIAL and
                    stat.S_ISCHR(path.stat().st_mode)):
                return path
            break
    raise OSError("external IMU USB identity mismatch")


def _state():
    c = http.client.HTTPConnection("127.0.0.1", 8766, timeout=.25)
    try:
        c.request("GET", "/api/state")
        r = c.getresponse()
        if r.status != 200:
            raise ValueError("telemetry HTTP %d" % r.status)
        raw = r.read(131073)
        if len(raw) > 131072:
            raise ValueError("oversized IMU snapshot")
        return json.loads(raw)["imu"]
    finally:
        c.close()


def _vec(values, n):
    if not isinstance(values, (list, tuple)) or len(values) != n or not all(
            type(x) in (float, int) and math.isfinite(x) for x in values):
        raise ValueError("invalid IMU vector")
    return tuple(values)


def _gravity(quat):
    q = _vec(quat, 4)
    n = math.sqrt(sum(x*x for x in q))
    if not .9 <= n <= 1.1:
        raise ValueError("invalid HI91 quaternion norm")
    w, x, y, z = (v/n for v in q)
    return (2*(w*y-x*z), -2*(w*x+y*z), -1+2*(x*x+y*y))


def _shared(row, path, wall, mono):
    if row.get("online") is not True or not isinstance(row.get("port"), str):
        raise ValueError("no shared IMU data")
    if not row["port"].startswith("/dev/") or os.path.realpath(row["port"]) != str(path):
        raise ValueError("shared IMU is not verified external port")
    ts = row.get("last_seen")
    if type(ts) not in (float, int) or not math.isfinite(ts) or not 0 <= wall-ts <= FRESH:
        raise ValueError("shared IMU timestamp stale/invalid")
    return ts, (mono-(wall-ts), _vec(row["gyro_rad_s"], 3), _gravity(row["quat"]))


def _other_owners(device_id, own_fd=None):
    """TIOCEXCL does not evict existing readers. Check before and after claiming."""
    ours = os.getpid()
    deny = []
    for proc in Path("/proc").iterdir():
        if not proc.name.isdigit():
            continue
        try:
            for d in (proc / "fd").iterdir():
                if int(proc.name) == ours and int(d.name) == own_fd:
                    continue
                try:
                    inode = d.stat()
                    if stat.S_ISCHR(inode.st_mode) and inode.st_rdev == device_id:
                        deny.append((int(proc.name), int(d.name)))
                except FileNotFoundError:
                    pass
        except (FileNotFoundError, ProcessLookupError):
            continue
    return deny


def _claim(path):
    device_id = path.stat().st_rdev
    if os.geteuid() != 0 or _other_owners(device_id):
        raise OSError("serial busy or cannot verify all serial owners")
    fd = os.open(DEVICE, os.O_RDONLY | os.O_NONBLOCK | os.O_NOCTTY | os.O_CLOEXEC)
    attrs = None
    try:
        if os.fstat(fd).st_rdev != device_id:
            raise OSError("external IMU changed while opening")
        fcntl.ioctl(fd, termios.TIOCEXCL)
        if _other_owners(device_id, fd):
            raise OSError("another process owns the external IMU")
        attrs = termios.tcgetattr(fd)
        raw = termios.tcgetattr(fd)
        raw[0:6] = [0, 0, termios.CS8|termios.CREAD|termios.CLOCAL, 0,
                    termios.B115200, termios.B115200]
        raw[6][termios.VMIN] = raw[6][termios.VTIME] = 0
        termios.tcsetattr(fd, termios.TCSANOW, raw)
        return fd, attrs
    except BaseException:
        _release(fd, attrs)
        raise


def _release(fd, attrs):
    try:
        if attrs is not None:
            termios.tcsetattr(fd, termios.TCSANOW, attrs)
    finally:
        try:
            fcntl.ioctl(fd, termios.TIOCNXCL)
        finally:
            os.close(fd)


def _frames(buf, stats):
    while len(buf) >= 6:
        pos = buf.find(b"\x5a\xa5")
        if pos < 0:
            del buf[:-1]
            break
        if pos:
            del buf[:pos]
        if len(buf) < 6:
            break
        n, crc = struct.unpack_from("<HH", buf, 2)
        if n != 76:
            del buf[:1]
            continue
        if len(buf) < 6+n:
            break
        payload = bytes(buf[6:6+n])
        if binascii.crc_hqx(buf[:4]+payload, 0) != crc:
            stats["crc_errors"] += 1
            del buf[:1]
            continue
        del buf[:6+n]
        if payload[0] != 0x91:
            continue
        try:
            stamp, = struct.unpack_from("<I", payload, 8)
            gyro = _vec(struct.unpack_from("<3f", payload, 24), 3)
            quat = struct.unpack_from("<4f", payload, 60)
            gravity = _gravity(quat)
            yield stamp, tuple(map(math.radians, gyro)), gravity, quat, _vec(struct.unpack_from("<3f",payload,12),3)
        except ValueError:
            stats["invalid_frames"] += 1


class ImuInput:
    """latest() returns (board_monotonic_seconds, gyro_rad_s, gravity) or None."""
    def __init__(self):
        self.source = "unavailable"
        self._stats = dict(samples=0, repeats=0, invalid_frames=0, crc_errors=0,
                           clock_resets=0, ownership_checks=0, max_owner_scan_ms=0.,
                           rx_reanchors=0, last_error="", mount="sensor axes assumed base_link")
        self._value = None
        self._attitude = None
        self._stop = threading.Event()
        self._thread = None
        self._guard = None
        self._owner_deadline = 0.
        self._owner_lost = threading.Event()
        self._fd = self._attrs = None

    @property
    def stats(self):
        return dict(self._stats, source=self.source, device=DEVICE)

    def latest(self):
        if self.source == "exclusive_readonly_hi91" and (
                self._owner_lost.is_set() or time.monotonic() >= self._owner_deadline):
            return None
        sample = self._value
        if sample is not None and 0 <= time.monotonic()-sample[0] <= FRESH:
            return sample
        return None

    def latest_attitude(self):
        sample=self.latest()
        att=self._attitude
        if sample and att and att[0]==sample[0]:
            return att  # (monotonic sample time, quaternion WXYZ, acceleration in g or None)
        return None

    def __enter__(self):
        try:
            path = _device()
            try:
                _state()
            except ConnectionRefusedError:
                self._fd, self._attrs = _claim(path)
                self.source = "exclusive_readonly_hi91"
                self._owner_deadline = time.monotonic() + OWNER_CHECK_S + OWNER_SCAN_BUDGET_S
                self._guard = threading.Thread(target=self._guard_owner,
                    args=(path, os.fstat(self._fd).st_rdev, self._fd), daemon=True)
                self._guard.start()
                target, args = self._serial, ()
            except (ValueError, KeyError, TypeError):
                # An answering service owns the collection role even when its
                # data are invalid. No concurrent direct reader in this case.
                self.source = "board_telemetry"
                target, args = self._http, (path,)
            else:
                self.source = "board_telemetry"
                target, args = self._http, (path,)
            self._thread = threading.Thread(target=target, args=args, daemon=True)
            self._thread.start()
        except (OSError, ValueError, http.client.HTTPException) as exc:
            self._stats["last_error"] = str(exc)
        return self

    def _http(self, path):
        last_stamp = None
        while not self._stop.is_set():
            try:
                row = _state()
                if Path(DEVICE).resolve(strict=True) != path:
                    raise OSError("external USB identity changed")
                ts, sample = _shared(row, path, time.time(), time.monotonic())
                if last_stamp == ts:
                    self._stats["repeats"] += 1
                elif last_stamp is not None and ts < last_stamp:
                    self._value = None
                    self._stats["clock_resets"] += 1
                    raise ValueError("shared IMU timestamp reversed")
                else:
                    quat=_vec(row["quat"],4)
                    acc=_vec(row["acc_g"],3) if row.get("acc_g") is not None else None
                    self._attitude=(sample[0],quat,acc)
                    self._value = sample
                    last_stamp = ts
                    self._stats["samples"] += 1
                    self._stats["last_error"] = ""
            except (AttributeError, KeyError, ValueError, TypeError, OSError,
                    http.client.HTTPException) as exc:
                self._value = None
                self._stats["last_error"] = str(exc)
            self._stop.wait(.015)

    def _guard_owner(self, path, device_id, fd):
        # /proc scanning can take hundreds of milliseconds on a busy RK3588.
        # It must never run on the thread which timestamps/drains UART bytes.
        try:
            while not self._stop.wait(OWNER_CHECK_S):
                start = time.monotonic()
                if _device() != path or _other_owners(device_id, fd):
                    raise OSError("external serial ownership changed")
                end = time.monotonic()
                self._stats["ownership_checks"] += 1
                self._stats["max_owner_scan_ms"] = max(self._stats["max_owner_scan_ms"],
                                                        1000*(end-start))
                if end >= self._owner_deadline:
                    raise OSError("external serial ownership verification expired")
                self._owner_deadline = end + OWNER_CHECK_S + OWNER_SCAN_BUDGET_S
        except (OSError, ValueError) as exc:
            self._owner_lost.set()
            self._stats["last_error"] = str(exc)
            self._value = None
            self._stop.set()

    def _serial(self):
        fd = self._fd
        buf = bytearray()
        last_tick = None
        last_read = None
        draining = False
        try:
            while not self._stop.is_set():
                now = time.monotonic()
                if now >= self._owner_deadline:
                    self._owner_lost.set()
                    self._stop.set()
                    raise OSError("external serial ownership verification expired")
                ready = select.select([fd], [], [], .04)[0]
                if not ready:
                    continue
                try:
                    raw = os.read(fd, 8192)
                except BlockingIOError:
                    continue
                if not raw:
                    raise OSError("external IMU serial disconnected")
                now = time.monotonic()
                if last_read is None or now-last_read > MAX_RX_GAP_S:
                    # Ignore buffered startup/backlog bytes, then wait for
                    # two successive, advancing, CRC-valid device timestamps.
                    last_tick = None
                    self._value = None
                    self._stats["rx_reanchors"] += 1
                    draining = True
                last_read = now
                if draining:
                    buf.clear()
                    # A single read is insufficient if the kernel queued >8192 bytes.
                    draining = bool(select.select([fd], [], [], 0)[0])
                    continue
                buf.extend(raw)
                newest = None
                for tick, gyro, gravity, quat, acc in _frames(buf, self._stats):
                    delta = None if last_tick is None else (tick-last_tick) & 0xffffffff
                    if delta == 0:
                        self._stats["repeats"] += 1
                        continue
                    last_tick = tick
                    if delta is None or delta >= 0x80000000:
                        newest = None
                        self._value = None
                        if delta is not None:
                            self._stats["clock_resets"] += 1
                        continue
                    newest = (now, gyro, gravity)
                    newest_attitude = (now,quat,acc)
                    self._stats["samples"] += 1
                if newest is not None and not select.select([fd], [], [], 0)[0]:
                    self._attitude = newest_attitude
                    self._value = newest
        except (OSError, ValueError) as exc:
            self._value = None
            self._stats["last_error"] = str(exc)

    def __exit__(self, *exc):
        self._stop.set()
        if self._thread is not None:
            self._thread.join()
        if self._guard is not None:
            self._guard.join()
        self._value = None
        if self._fd is not None:
            _release(self._fd, self._attrs)
            self._fd = None

"""Bounded V67 acquisition. Policy child has no devices or networking.

This process reads two RS02 registers. The only CAN transmit routine accepts
an axis and a register, never a payload, control ID or policy output.
"""
import argparse
import collections
import hashlib
import json
import math
from pathlib import Path
import re
import socket
import struct
import subprocess
import threading
import time

from lope12_calibration import load_calibration

ACTIVE = {"spi1.1": tuple(range(1, 7)), "spi4.0": (1, 2, 3), "spi4.1": (1, 2, 3)}
POS, VEL = 0x7019, 0x701B
FRAME = struct.Struct("=IB3x8s")
NS = getattr(socket, "SO_TIMESTAMPNS_NEW", 64)
TS = struct.Struct("=qq")
HOST = 0xfd
MAX_AGE = 0.2


def read_request(spi, mid, reg):
    if mid not in ACTIVE[spi] or reg not in (POS, VEL):
        raise ValueError("address or register is outside read allowlist")
    return FRAME.pack(0x91000000 | HOST << 8 | mid, 8, struct.pack("<H6x", reg))


def decode(spi, raw):
    if len(raw) != FRAME.size:
        return None
    addr, dlc, data = FRAME.unpack(raw)
    mid = (addr >> 8) & 255
    if dlc != 8 or mid not in ACTIVE[spi] or addr != (0x91000000 | mid << 8 | HOST):
        return None
    reg, pad, v = struct.unpack("<HHf", data)
    if reg not in (POS, VEL) or pad or not math.isfinite(v):
        return None
    return mid, reg, v


def rx_time(cmsg):
    for typ, k, data in cmsg:
        if (typ,k)==(socket.SOL_SOCKET,NS) and len(data)==TS.size:
            s,ns=TS.unpack(data)
            age = time.time_ns()-(s*10**9+ns)
            if 0 <= age < 10**9 and 0 <= ns < 10**9:
                return time.monotonic()-age/1e9
    return None


def link_name(spi):
    names = [x.name for x in (Path("/sys/bus/spi/devices")/spi/"net").iterdir()]
    if len(names)!=1 or not re.fullmatch(r"can\d+",names[0]):
        raise RuntimeError("cannot identify " + spi)
    return names[0]


class MotorInputs:
    def __init__(self):
        self.samples, self.routes, self.sockets = {}, {}, {}
        self.requests = collections.Counter()
        self.replies = collections.Counter()
        self.observed_types = collections.Counter()
        self.errors = collections.Counter()
        self.stop = threading.Event()
        self.fatal = None

    def __enter__(self):
        try:
            for spi in ACTIVE:
                name = link_name(spi)
                if name in self.routes.values():
                    raise RuntimeError("duplicate physical interface")
                sock=socket.socket(socket.AF_CAN,socket.SOCK_RAW,socket.CAN_RAW)
                self.sockets[spi]=sock
                # All frames visible on this socket are counted by message type, including
                # other readers. Enable own-message loopback for the diagnostic counter.
                sock.setsockopt(socket.SOL_CAN_RAW, socket.CAN_RAW_RECV_OWN_MSGS, 1)
                sock.setsockopt(socket.SOL_SOCKET, NS, 1)
                sock.bind((name,))
                sock.setblocking(False)
                self.routes[spi]=name
            self.thread=threading.Thread(target=self._loop,daemon=True)
            self.thread.start()
        except BaseException:
            for s in self.sockets.values(): s.close()
            raise
        return self

    def __exit__(self,*args):
        self.stop.set(); self.thread.join(timeout=2)
        for s in self.sockets.values(): s.close()

    def _loop(self):
        # Six slots per 20 ms. One addressed motor on each bus at most per slot.
        slot=0
        nxt=time.monotonic()
        try:
            while not self.stop.is_set():
                now=time.monotonic()
                if now>=nxt:
                    for spi,sock in self.sockets.items():
                        if slot<len(ACTIVE[spi]):
                            mid=ACTIVE[spi][slot]
                            for reg in (POS,VEL):
                                try:
                                    sock.send(read_request(spi,mid,reg))
                                    self.requests[spi]+=1
                                except OSError as e:
                                    self.errors[(spi,e.errno)]+=1
                    slot=(slot+1)%6
                    nxt=max(nxt+0.020/6,now+0.0005)
                for spi,sock in self.sockets.items():
                    for _ in range(80):
                        try:
                            raw,anc,flags,_=sock.recvmsg(FRAME.size, socket.CMSG_SPACE(TS.size))
                        except BlockingIOError: break
                        if flags & (socket.MSG_TRUNC|socket.MSG_CTRUNC): continue
                        if len(raw)==FRAME.size:
                            addr=FRAME.unpack(raw)[0]
                            if addr>>29==4: self.observed_types[(spi,(addr>>24)&31)]+=1
                        val=decode(spi,raw)
                        ts=rx_time(anc) if val else None
                        if val and ts is not None:
                            mid,reg,v=val
                            self.samples[spi,mid,reg]=ts,v
                            self.replies[(spi,mid,reg)]+=1
                self.stop.wait(max(0,min(0.0008,nxt-time.monotonic())))
        except Exception as exc:
            self.fatal=repr(exc)

    def report(self):
        def flat(c):
            return {"/".join(map(str,k)) if isinstance(k,tuple) else k:v for k,v in c.items()}
        return dict(physical_spi_to_linux=self.routes,register_read_requests=flat(self.requests),
                    register_reply_counts=flat(self.replies),observed_bus_types=flat(self.observed_types),
                    socket_errors=flat(self.errors),fatal=self.fatal)


def observation(cal, samples, imu, now):
    q,dq,ages,errors=[],[],[],[]
    for axis in cal.joints:
        pair = [samples.get((axis.spi,axis.motor_id,r)) for r in (POS,VEL)]
        missing=[n for n,p in zip(("pos","vel"),pair) if p is None or not 0<=now-p[0]<=MAX_AGE]
        if missing:
            errors.append(axis.leg+"."+axis.joint+" "+"/".join(missing))
            continue
        try:
            q.append(axis.position(pair[0][1])); dq.append(axis.velocity(pair[1][1]))
            ages.append((now-min(p[0] for p in pair))*1000)
        except ValueError as exc: errors.append(str(exc))
    if imu is None or not 0<=now-imu[0]<=MAX_AGE: errors.append("external IMU")
    t=int(now*10**6)
    if errors: return {"skip":", ".join(errors),"t_us":t}
    return dict(t_us=t,q_rad=q,dq_rad_s=dq,joint_age_ms=ages,imu_age_ms=(now-imu[0])*1000,
                gyro_rad_s=imu[1],gravity_body=imu[2])


def run(args):
    from v67_shadow_imu import ImuInput
    root=Path(args.root).resolve()
    cal=load_calibration(root/"v67-calibration.json")
    out=Path(args.output)
    out.mkdir(exist_ok=False,parents=True)
    cmd=["systemd-run","--quiet","--pipe","--wait","--collect","--service-type=exec",
         "-p","User=nobody","-p","NoNewPrivileges=yes","-p","PrivateDevices=yes",
         "-p","RestrictAddressFamilies=AF_UNIX","-p","CapabilityBoundingSet=",
         "-p","SystemCallFilter=~socket socketpair","-p","ProtectSystem=strict","-p","ProtectHome=yes",
         "-E","ORT_DYLIB_PATH="+str(root/"lib/libonnxruntime.so"),
         str(root/"bin/lope12_shadow"),str(root/"model")]
    report={"clock":"board CLOCK_MONOTONIC","duration_requested_s":args.seconds,
            "position_register":"0x7019","velocity_register":"0x701b",
            "calibration_sha256":hashlib.sha256((root/"v67-calibration.json").read_bytes()).hexdigest(),
            "imu_mount":"identity, unverified","actuation":False,
            "child_restrictions":cmd[6:cmd.index("-E")]}
    with (out/"policy.ndjson").open("x") as log, (out/"stderr.log").open("x") as err:
        child=subprocess.Popen(cmd,stdin=subprocess.PIPE,stdout=subprocess.PIPE,stderr=err,
                               universal_newlines=True,bufsize=1)
        try:
            line=child.stdout.readline()
            if not line or json.loads(line).get("kind")!="ready":
                raise RuntimeError("no ready event from sandboxed policy")
            log.write(line); log.flush()
            with ImuInput() as imu, MotorInputs() as motors:
                # Synchronize only after inference warmup; each missing field becomes a skip.
                start=nxt=time.monotonic(); deadline=start+args.seconds
                seen=collections.Counter()
                start_fail=collections.Counter()
                while time.monotonic()<deadline:
                    si=imu.latest()
                    samples=motors.samples.copy()
                    row=observation(cal,samples,si,time.monotonic())
                    if motors.fatal: row={"skip":"CAN input thread: "+motors.fatal,"t_us":row["t_us"]}
                    child.stdin.write(json.dumps(row,allow_nan=False,separators=(",",":"))+"\n")
                    child.stdin.flush()
                    reply=child.stdout.readline()
                    if not reply: raise RuntimeError("policy stopped before sample reply")
                    obj=json.loads(reply); seen[obj["kind"]]+=1; log.write(reply)
                    if obj["kind"]=="shadow":
                        # Store gate counts only, never the measured posture time series.
                        failures=[]
                        if row["gravity_body"][2]>=-0.85: failures.append("gravity_z")
                        for leg,name,sign in ((0,"FR",1),(1,"FL",-1),(2,"RR",1),(3,"RL",-1)):
                            if not 0.30 <= sign*row["q_rad"][3*leg+2] < 0.85:
                                failures.append(name+"_knee")
                        if obj["in_start_pose_window"] != (not failures):
                            raise RuntimeError("shadow start-window diagnostic disagrees with policy worker")
                        start_fail.update(failures)
                    nxt+=0.005
                    delay=nxt-time.monotonic()
                    if delay>0: time.sleep(delay)
                    elif delay < -0.005: nxt=time.monotonic()
                report.update(duration_s=time.monotonic()-start,outputs=dict(seen),imu_source=imu.source,
                              start_window_failed_counts=dict(start_fail))
            report.update(can=motors.report(),imu_stats=imu.stats)
            child.stdin.close()
            if child.wait(timeout=10): raise RuntimeError("policy exited with failure")
        finally:
            if child.poll() is None:
                child.stdin.close()
                try: child.wait(timeout=5)
                except subprocess.TimeoutExpired: child.terminate(); child.wait(timeout=3)
            (out/"acquisition.json").write_text(json.dumps(report,indent=2,allow_nan=False)+"\n")


if __name__=="__main__":
    ap=argparse.ArgumentParser()
    ap.add_argument("--root",default="/opt/doso-v67-shadow")
    ap.add_argument("--output",required=True)
    ap.add_argument("--seconds",type=int,default=20,choices=range(1,121),metavar="1..120")
    run(ap.parse_args())

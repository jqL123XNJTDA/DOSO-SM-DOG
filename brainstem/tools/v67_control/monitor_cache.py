"""One-way telemetry for the legacy dashboard, on the same Linux boot/monotonic clock.

The supervisor owns CAN/IMU. Its hot path only stores an immutable frame reference.
The background thread serializes an allowlist of measurements to a root-owned tmpfs
directory. Consumers cannot send commands or renew the supervisor's control lease.
Also installed as /opt/doso-can-monitor/monitor_cache.py. Python 3.8+.
"""
import json
import logging
import math
import os
from pathlib import Path
import re
import sys
import tempfile
import threading
import time

CACHE = Path("/run/doso-v67-control/monitor.json")
SCHEMA = "v67-monitor/1"
TTL = .65
IMU_TTL = 1.
VBUS_TTL = 3.
CAL_TTL = 1.
AXES = ("hip", "thigh", "calf")
LAYOUT = tuple((spi, mid+j) for spi, mid in
               (("spi1.1",1),("spi1.1",4),("spi4.0",1),("spi4.1",1)) for j in range(3))
INDEX = {key:i for i,key in enumerate(LAYOUT)}
SPIS = frozenset(spi for spi,_ in LAYOUT)


def number(x):
    return type(x) in (int,float) and abs(x)<=sys.float_info.max and math.isfinite(x)


def age(now, stamp):
    return now-stamp if number(stamp) and 0<stamp<=now else None


def vector(x, n):
    return isinstance(x,(list,tuple)) and len(x)==n and all(number(v) for v in x)


def pack(frame, imu):
    """Build a snapshot using measurement timestamps only. No hardware or network I/O."""
    s = {"schema":SCHEMA, "stamp":frame.get("sample_stamp"), "names":{}, "errors":[]}
    names = frame.get("bus_names",{})
    for spi in SPIS:
        iface=names.get(spi) if isinstance(names,dict) else None
        if isinstance(iface,str) and re.fullmatch(r"can[0-9]+",iface):
            s["names"][spi]=iface
        if any(isinstance(v,str) and v.startswith(spi+": ") for v in frame.get("transport_blockers",())):
            s["errors"].append(spi)
    for k in ("raw_mech_rad","raw_position_stamp","vbus_v","vbus_stamp"):
        row=frame.get(k)
        s[k]=[x if number(x) else None for x in row] if isinstance(row,(list,tuple)) and len(row)==12 else [None]*12
    s["imu"]=None
    if imu is not None:
        for _ in range(2):
            a=imu.latest(); att=imu.latest_attitude()
            if not a or not att or a[0]!=att[0]:continue
            stamp,gyro,_=a
            if number(stamp) and vector(gyro,3) and vector(att[1],4):
                s["imu"]=dict(stamp=stamp,gyro=gyro,q=att[1],acc=att[2] if vector(att[2],3) else None,
                              port=imu.stats.get("device"))
            break
    return s


class Publisher:
    def __init__(self,path=CACHE):
        self.path=Path(path); self.latest=None; self.quit=threading.Event()
        self.worker=threading.Thread(target=self._run,daemon=True,name="v67-dashboard-cache")
        self.worker.start()

    def publish(self,frame,imu=None):
        # io.sample supplies a new frame dict/arrays every call; never mutate after publishing.
        self.latest=(frame,imu)

    def _run(self):
        period=.10
        next_log=0.
        while not self.quit.is_set():
            entry=self.latest
            if entry:
                try:
                    # Never refresh an old measurement timestamp on disk.
                    packet=pack(*entry)
                    data=json.dumps(packet,separators=(",",":"),allow_nan=False).encode()
                    with tempfile.NamedTemporaryFile(dir=self.path.parent,prefix=".monitor.",delete=False) as f:
                        temp=f.name
                        try:
                            f.write(data); f.flush();os.chmod(temp,0o644)
                        except BaseException:
                            f.close(); os.unlink(temp); raise
                    try:os.replace(temp,self.path)
                    finally:
                        try:os.unlink(temp)
                        except FileNotFoundError:pass
                except Exception:
                    if time.monotonic()>=next_log:
                        logging.getLogger(__name__).exception("cannot publish read-only dashboard cache")
                        next_log=time.monotonic()+30
            self.quit.wait(period)

    def close(self):
        self.quit.set();self.worker.join(timeout=1)


class Reader:
    def __init__(self,ports,path=CACHE,clock=time.monotonic):
        self.ports=tuple(ports); self.path=Path(path); self.clock=clock
        self.imu=_Endpoint(self.imu_snapshot);self.calibration=_Endpoint(self.cal_snapshot)

    def _read(self):
        try:
            with self.path.open("rb") as f:blob=f.read(32769)
            if len(blob)>32768:return {}
            s=json.loads(blob)
            if (not isinstance(s,dict) or s.get("schema")!=SCHEMA or
                not isinstance(s.get("names"),dict) or not isinstance(s.get("errors"),list) or
                any(not isinstance(s.get(k),list) or len(s[k])!=12 for k in
                    ("raw_mech_rad","raw_position_stamp","vbus_v","vbus_stamp"))): return {}
            dt=age(self.clock(),s.get("stamp"))
            return s if dt is not None and dt<TTL else {}
        except (OSError,ValueError,TypeError,OverflowError,RecursionError):
            return {}

    def _rows(self,s):
        now=self.clock()
        for leg,spi,port,ids in self.ports:
            name=s.get("names",{}).get(spi)
            connected=isinstance(name,str) and bool(re.fullmatch(r"can[0-9]+",name))
            bus=("WAIT" if not s else "IO-ERROR" if spi in s["errors"] else "READY" if connected else "MISSING")
            for joint,mid in zip(AXES,ids):
                i=INDEX[spi,mid]
                p=s["raw_mech_rad"][i] if s else None
                pt=s["raw_position_stamp"][i] if s else None
                pa=age(now,pt)
                volt=s["vbus_v"][i] if s else None
                va=age(now,s["vbus_stamp"][i]) if s else None
                if not number(volt) or not 0<=volt<=100: va=None
                if not number(p): pa=None
                yield leg,spi,port,name if connected else None,bus,joint,mid,p,pt,pa,volt,va

    def cal_snapshot(self):
        s=self._read();rows=[]
        for leg,spi,port,_,bus,joint,mid,p,pt,pa,_,_ in self._rows(s):
            online=bus=="READY" and pa is not None and pa<CAL_TTL
            rows.append(dict(leg=leg,spi=spi,port=port,joint=joint,id=mid,
                             state="online" if online else ("unavailable" if bus!="READY" else "stale"),
                             age_ms=int(pa*1000) if pa is not None else None,
                             frame_seq=int(pt*1e6) if online else None,raw_rad=p if online else None))
        return dict(ttl_ms=int(CAL_TTL*1000),joints=rows)

    def snapshot(self,pose=False):
        s=self._read();buses={}
        for leg,spi,port,name,bus,joint,mid,p,pt,pa,volt,va in self._rows(s):
            out=buses.setdefault(leg,dict(leg=leg,spi=spi,port=port,iface=name,state=bus,shared=True,motors=[]))
            valid=bus=="READY" and pa is not None and pa<TTL
            vvalid=bus=="READY" and va is not None and va<VBUS_TTL
            recent=min([v for v in (pa,va) if v is not None],default=None)
            out["motors"].append(dict(id=mid,status="online" if valid or vvalid else "offline" if bus=="READY" else "unknown",
                                age_s=round(recent,1) if recent is not None else None,
                                voltage=round(volt,2) if vvalid else None,motor_rad=p if valid else None,
                                position_age_ms=round(pa*1000) if valid else None))
        return dict(sequence=int(s["stamp"]*1e6) if s else 0,fresh=bool(s),buses=list(buses.values()),
                    timeout_s=VBUS_TTL,imu=self._imu(s))

    def imu_snapshot(self):
        return self._imu(self._read())

    def _imu(self,s):
        out=dict(state="source_error" if not s else "no_data",source="board_telemetry",upstream="v67_control",
                 port=None,baud=115200,frame_ts=None,age_ms=None,hz=None,sample=None)
        r=s.get("imu")
        if not isinstance(r,dict):return out
        dt=age(self.clock(),r.get("stamp")); q=r.get("q");gy=r.get("gyro")
        if dt is None or dt>=IMU_TTL or not vector(q,4) or not vector(gy,3):return out
        n=math.hypot(*q)
        if not .9<=n<=1.1:return out
        w,x,y,z=q=[v/n for v in q]
        rpy=[math.atan2(2*(w*x+y*z),1-2*(x*x+y*y)),math.asin(max(-1.,min(1.,2*(w*y-z*x)))),
             math.atan2(2*(w*z+x*y),1-2*(y*y+z*z))]
        dps=list(map(math.degrees,gy))
        if not vector(dps,3):return out
        out.update(state="online",port=r.get("port") if isinstance(r.get("port"),str) else None,
                   frame_ts=r["stamp"],age_ms=int(dt*1000),sample=dict(quat_wxyz=q,rpy_deg=list(map(math.degrees,rpy)),
                   gyro_dps=dps,accel_g=r.get("acc") if vector(r.get("acc"),3) else None))
        return out


class _Endpoint:
    def __init__(self,callback):
        self.snapshot=callback

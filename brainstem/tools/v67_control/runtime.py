"""Local V67 motor supervisor. HTTP threads do not run the control loop."""
import hashlib
import hmac
import json
import logging
import math
import os
import secrets
import threading
import time
from pathlib import Path

from .guard import AXES, LIMITS, Guard

LOG=logging.getLogger("v67.control")
HZ=100

def save_json(path, data, durable=False):
    path=Path(path)
    tmp=path.with_suffix(".new")
    with tmp.open("w",encoding="utf-8") as f:
        json.dump(data,f,ensure_ascii=False,allow_nan=False); f.write("\n")
        if durable: f.flush(); os.fsync(f.fileno())
    os.replace(tmp,path)
    if durable:
        fd=os.open(path.parent,os.O_RDONLY)
        try: os.fsync(fd)
        finally: os.close(fd)

def previous_latch(path):
    try:
        r=json.loads(Path(path).read_bytes())
        if not isinstance(r,dict) or r.get("state") not in ("idle","active","tripped"):
            raise ValueError("invalid latch record")
        if r.get("state")=="idle": return ""
        return ("上次运行未正常结束，须确认失能" if r.get("state")=="active" else str(r["reason"]) or "锁存原因未知，须确认失能")[:240]
    except FileNotFoundError: return ""
    except (OSError,ValueError,KeyError,TypeError): return "锁存记录损坏，须确认失能"

def finite(x):
    return type(x) in (float,int) and math.isfinite(x)

def age(now,t):
    return round(1000*(now-t),1) if finite(t) and 0<t<=now else None

def vector(s,k,n):
    x=s.get(k)
    return list(x) if isinstance(x,(tuple,list)) and len(x)==n else [None]*n

class Supervisor:
    def __init__(self,commission,factory,marker,imu=None,cache=None):
        self.marker=Path(marker)
        self.guard=Guard(commission,latched_reason="")
        self.need_stop=False
        self.factory,self.imu,self.cache=factory,imu,cache
        self.io=None; self.frame={}; self.last_frame_at=0.; self.last_err="正在打开传感器"
        self.lock=threading.RLock()
        self.quit=threading.Event(); self.lease=None; self.last_guard_stop=0.
        self.loop_gap_ms=0.;self.worst_gap_ms=0.;self.last=None
        self.thread=threading.Thread(target=self.loop,daemon=True,name="v67-joint-supervisor")

    def boot(self): self.thread.start()
    def persist(self,state,reason=""): save_json(self.marker,dict(state=state,reason=reason),True)
    def fail(self,reason,send=True):
        self.lease=None; self.need_stop=True
        was=self.guard.state
        self.guard.stop(time.monotonic(),reason)
        if send and self.io is not None:
            try: self.io.request_stop()
            except Exception: LOG.exception("stop transmission")
        if was!="TRIPPED":
            LOG.warning("latched: %s",reason)
            try:self.persist("tripped",self.guard.trip_reason)
            except OSError:LOG.exception("cannot persist trip latch")

    def loop(self):
        nxt=time.monotonic(); retry=0.
        while not self.quit.is_set():
            try:
                if self.io is None and time.monotonic()>=retry:
                    retry=time.monotonic()+1
                    io=self.factory()
                    try: io.open()
                    except Exception:
                        try:io.close()
                        except Exception:pass
                        raise
                    with self.lock:
                        self.io=io
                        if self.need_stop:io.request_stop()
                io=self.io
                if io is not None:
                    sample=io.sample()
                    now=time.monotonic()
                    with self.lock:
                        self.last_err="";self.frame=sample;self.last_frame_at=now
                        self.loop_gap_ms=(now-self.last)*1000 if self.last else 0.
                        self.worst_gap_ms=max(self.loop_gap_ms,self.worst_gap_ms);self.last=now
                        prev=self.guard.state
                        decision=self.guard.tick(now,sample)
                        if decision.op=="disable":
                            self.lease=None; self.need_stop=True
                            io.request_stop()
                            if prev!="TRIPPED":
                                LOG.warning("guard trip: %s",decision.reason)
                                self.persist("tripped",decision.reason)
                        elif decision.op=="torque":
                            if self.need_stop or not self.lease:
                                self.fail("没有有效的启动会话")
                            else: io.send_torque(decision.torque_nm)
                        if self.need_stop: io.maintain_stop()
                    if self.cache is not None:self.cache.publish(sample,self.imu)
            except BlockingIOError:
                self.quit.wait(.005)
            except Exception as exc:
                with self.lock:
                    self.last_err="驱动采集异常："+str(exc)[:160]
                    self.guard.invalidate_live(self.last_err)
                    if self.guard.active:
                        self.fail(self.last_err)
                    elif self.need_stop and self.io:
                        try:self.io.maintain_stop()
                        except Exception:pass
                self.quit.wait(.015)
            nxt+=1/HZ
            now=time.monotonic()
            if nxt<now: nxt=now
            self.quit.wait(max(0.,nxt-now))

    def status(self):
        with self.lock:
            now=time.monotonic();s=self.frame; st=self.guard.status(now,s)
            blockers=list(dict.fromkeys(([self.last_err] if self.last_err else [])+list(st["blockers"])+list(s.get("transport_blockers",[]))))
            stale=(not self.last_frame_at or now-self.last_frame_at>.5)
            if stale:blockers.append("本机保护循环尚无新数据")
            q=vector(s,"q_rad",12);dq=vector(s,"dq_rad_s",12)
            qs=vector(s,"position_stamp",12);vs=vector(s,"velocity_stamp",12)
            ages=[age(now,t) for t in qs]; vs_age=[age(now,t) for t in vs]
            q=[x if finite(x) and a is not None and a<500 and not stale else None for x,a in zip(q,ages)]
            dq=[x if finite(x) and a is not None and a<500 and not stale else None for x,a in zip(dq,vs_age)]
            if self.guard.state=="IDLE":
                ts=vector(s,"status_stamp",12);en=vector(s,"enabled",12)
                if not all(isinstance(x,bool) and finite(t) and 0<=now-t<=.5 for x,t in zip(en,ts)):
                    blockers.append("等待 12 台驱动状态回报")
                if any(x is True and finite(t) and 0<=now-t<=.5 for x,t in zip(en,ts)):
                    blockers.append("待机检测到仍在运行的驱动，请先点击一键失能")
                for name,x,(lo,hi) in zip(AXES,q,LIMITS):
                    if x is not None and not lo<=x<=hi:
                        blockers.append(f"{name} 估算 {math.degrees(x):.2f}°，超出模型范围 [{math.degrees(lo):.2f}°, {math.degrees(hi):.2f}°]")
            ia=age(now,s.get("imu_stamp"))
            grav=s.get("gravity_body") if ia is not None and ia<=500 and not stale else None
            tilt=None
            if isinstance(grav,(list,tuple)) and len(grav)==3 and all(finite(x) for x in grav):
                n=math.sqrt(sum(x*x for x in grav))
                if n>.9:tilt=math.degrees(math.acos(max(-1.,min(1.,-grav[2]/n))))
            quat=None
            if self.imu and grav is not None:
                att=self.imu.latest_attitude()
                if att and 0<=now-att[0]<.5: quat=att[1]
            confirmed=bool(self.need_stop and not stale and s.get("stop_confirmed") is True)
            return dict(state=st["state"],active=st["active"],ready=bool(st["can_start"] and not blockers and not stale and not self.need_stop),
                        live_preflight=st["live_preflight"],
                        reasons=blockers,can_reset=bool(st["can_reset"]),
                        commissioned=st["commissioned"],commission_source=self.guard.commission.authority,
                        trip_reason=st["trip_reason"],progress=st["progress"],
                        disable_confirmed=confirmed,can_stop=True,stop_pending=self.need_stop and not confirmed,
                        disable_ack=[bool(self.need_stop and not stale and x is True) for x in vector(s,"disable_ack",12)],
                        target_rad=st["target_rad"],torque_nm=st["torque_nm"],
                        telemetry=dict(q_rad=q,dq_rad_s=dq,joints_online=sum(v is not None for v in q),
                            joint_age_ms=ages,speed_rad_s=max((abs(x) for x in dq if x is not None),default=None),
                            imu_age_ms=ia,gravity_body=grav,quat_wxyz=quat,tilt_deg=tilt,
                            target_rad=st["target_rad"],torque_nm=st["torque_nm"],enabled=s.get("enabled"),
                            faults=s.get("fault"),drive_timeout_ticks=s.get("drive_timeout_ticks"),
                            loop_gap_ms=round(self.loop_gap_ms,2),max_loop_gap_ms=round(self.worst_gap_ms,2)))

    def start_ticket(self):
        io=self.io
        return (io,io.stop_generation if io else None)

    def start(self,ticket):
        io,gen=ticket
        if not io: return 409,dict(ok=False,error="驱动通道未就绪")
        with self.lock:
            if io is not self.io or gen!=io.stop_generation:return 409,dict(ok=False,error="启动已由失能操作取消")
            state=self.status()
            if not state["ready"]: return 409,dict(ok=False,error="；".join(state["reasons"]) or "当前不可启动")
            now=time.monotonic(); self.guard.heartbeat(now)
            d=self.guard.start(now,self.frame)
            if d.op!="enable":return 409,dict(ok=False,error=d.reason or "启动被保护拒绝")
            try:
                self.persist("active")
                io.authorize_start(gen); io.enable()
                self.lease=secrets.token_urlsafe(24)
            except Exception as exc:
                self.fail("启动中止："+str(exc)[:120])
                return 409,dict(ok=False,error=self.guard.trip_reason)
            LOG.warning("operator started 10s supported stand")
            return 200,dict(ok=True,lease=self.lease,state=self.guard.state)

    def stop(self):
        # Inhibit the transport BEFORE competing for the control-loop lock.
        io=self.io; sent=False
        if io:
            try:io.request_stop();sent=True
            except Exception:LOG.exception("immediate stop")
        with self.lock:
            self.fail("操作员一键失能",send=False)
            return 202,dict(ok=True,requested=True,transmission_attempted=sent,confirmed=False)

    def reset(self):
        io,gen=self.start_ticket()
        with self.lock:
            if io is None or not self.status()["can_reset"]:
                return 409,dict(ok=False,error="需要12台电机的失能确认及无故障的新鲜反馈")
            try: io.release_stop(gen)
            except Exception:return 409,dict(ok=False,error="失能确认已过期或有新的失能请求")
            d=self.guard.reset(time.monotonic(),self.frame)
            if d.reason:
                io.request_stop();return 409,dict(ok=False,error=d.reason)
            try:self.persist("idle")
            except OSError:
                self.fail("未能写入复位记录，维持失能");return 503,dict(ok=False,error=self.guard.trip_reason)
            self.need_stop=False;self.lease=None
            return 200,dict(ok=True,state=self.guard.state)

    def heartbeat(self,token):
        with self.lock:
            if not isinstance(token,str) or not self.lease or not hmac.compare_digest(token,self.lease):
                return 409,dict(ok=False,error="启动会话已结束")
            self.guard.heartbeat(time.monotonic())
            return 200,dict(ok=True)

    def shutdown(self):
        self.quit.set()
        if self.guard.active:
            self.stop()
        self.thread.join(timeout=2)
        if self.io:self.io.close()

"""Deterministic supervisor/API integration, simulated measurements only.

    python -B -m unittest discover -s tools/v67_control -p test_runtime.py -v

The control loop is the production loop. Its time source and event waits are
virtual. The transport double records Python calls; it cannot open hardware,
send packets or access the network. Tests use only a temporary latch file.
"""
import io
import json
import os
import sys
import tempfile
import threading
import unittest
from email.message import Message
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import patch

sys.path.insert(0,str(Path(__file__).absolute().parents[1]))
from v67_control import runtime, server
from v67_control.guard import CAP, REFERENCE, Commission


class Clock:
    def __init__(self): self.now=500.
    def monotonic(self):return self.now
    def monotonic_ns(self):return int(self.now*1e9)


class Steps:
    def __init__(self,clock):self.clock=clock;self.remaining=0
    def is_set(self):return self.remaining<=0
    def wait(self,dt):self.remaining-=1;self.clock.now+=max(.000001,dt)


class MemoryBus:
    def __init__(self,clock):
        self.clock=clock;self.stop_generation=0;self.enabled=False;self.inhibited=True
        self.ack=[False]*12;self.speed=[0.]*12;self.history=[];self.stop_event=threading.Event()
    def open(self):pass
    def sample(self):
        t=self.clock.now;q=list(REFERENCE);q[2]=.412
        return dict(q_rad=q,dq_rad_s=list(self.speed),enabled=[self.enabled]*12,
                    gyro_rad_s=[0.]*3,gravity_body=[0.,0.,-1.],imu_stamp=t,
                    status_stamp=[t]*12,position_stamp=[t]*12,velocity_stamp=[t]*12,
                    joint_stamp=[t]*12,vbus_stamp=[t]*12,vbus_v=[47.]*12,temp_c=[24.]*12,
                    fault=[0]*12,run_mode=[0]*12,drive_timeout_ticks=[1000]*12,
                    transport_blockers=[],sample_stamp=t,disable_ack=list(self.ack),stop_confirmed=all(self.ack))
    def authorize_start(self,gen):
        if gen!=self.stop_generation:raise RuntimeError("STOP superseded ticket")
        self.history.append(("authorize",gen));self.inhibited=False
    def enable(self):
        if self.inhibited:raise RuntimeError("inhibited")
        self.history.append(("enable",));self.enabled=True
    def send_torque(self,t):
        if self.inhibited or not self.enabled:raise RuntimeError("torque while inhibited")
        self.history.append(("torque",tuple(t)))
    def request_stop(self):
        self.stop_generation+=1;self.inhibited=True;self.enabled=False;self.ack=[False]*12
        self.history.append(("stop",self.stop_generation));self.stop_event.set()
    def maintain_stop(self):self.history.append(("maintain_stop",))
    def release_stop(self,gen):
        self.history.append(("release",gen))
        if gen!=self.stop_generation or not self.inhibited or not all(self.ack):raise RuntimeError("ACK invalidated")
    def close(self):pass


class LocalHTTP:
    access=server.HTTP.access
    def __init__(self,api,path,body,origin=None,csrf=None):
        self.server=SimpleNamespace(api=api,canonical="fixture.local:8443")
        self.path=path;self.headers=Message();self.headers["Host"]=self.server.canonical
        self.headers["Authorization"]=api.basic
        if origin:self.headers["Origin"]=origin
        if csrf:self.headers["X-CSRF-Token"]=csrf
        body=json.dumps(body).encode();self.headers["Content-Length"]=str(len(body))
        self.headers["Content-Type"]="application/json";self.rfile=io.BytesIO(body)
        self.result=None
    def reply(self,code,data,**kw):self.result=(code,data)


class RuntimeIntegration(unittest.TestCase):
    def setUp(self):
        self.tmp=tempfile.TemporaryDirectory();self.addCleanup(self.tmp.cleanup)
        self.marker=Path(self.tmp.name)/"latch.json";self.clock=Clock()
        for module in (runtime,server):
            p=patch.object(module,"time",self.clock);p.start();self.addCleanup(p.stop)
        if os.name=="nt":
            # Windows cannot fsync a directory handle via os.open. Preserve the real
            # atomic JSON/replace path. Linux exercises the original directory fsync.
            original=runtime.save_json
            p=patch.object(runtime,"save_json",side_effect=lambda path,data,durable=False:original(path,data,False))
            p.start();self.addCleanup(p.stop)
        self.construct()
    def construct(self,approved=True):
        com=Commission((),"fixture", (36.,55.),50.,(50.,)*12) if approved else Commission(("现场验收未完成",))
        self.bus=MemoryBus(self.clock);bus=self.bus
        self.sup=runtime.Supervisor(com,lambda:bus,self.marker)
        self.sup.quit=Steps(self.clock);self.api=server.API(self.sup,"fixture-not-a-real-secret")
    def steps(self,n):
        self.sup.quit.remaining=n;self.sup.loop()
        self.assertEqual(self.sup.last_err,"")
    def warm(self):
        self.steps(110);s=self.api.state();self.assertTrue(s["ready"],s["reasons"])
        return s["start_nonce"]
    def start(self):
        nonce=self.warm();self.assertTrue(nonce)
        code,r=self.api.action("start",{"start_nonce":nonce})
        self.assertEqual(code,200,r);self.assertTrue(r["lease"])
        self.assertEqual(self.api.action("start",{"start_nonce":nonce})[0],409)
        self.steps(3);self.assertEqual(self.api.state()["state"],"RISING")
        self.assertEqual(next(d[1] for d in self.bus.history if d[0]=="torque"),(0.,)*12)
        return r["lease"]
    def persisted(self):return json.loads(self.marker.read_bytes())

    def test_uncommissioned_never_authorizes_enables_or_commands(self):
        self.construct(False);self.steps(135)
        healthy=self.api.state()
        self.assertTrue(healthy["live_preflight"]["passed"]);self.assertFalse(healthy["ready"]);self.assertIsNone(healthy["start_nonce"])
        self.assertEqual(self.bus.history,[])
        self.bus.enabled=True;self.steps(2)
        s=self.api.state();self.assertFalse(s["commissioned"]);self.assertFalse(s["ready"]);self.assertIsNone(s["start_nonce"])
        self.assertFalse(s["live_preflight"]["passed"])
        # Even if the UI were broken, the authoritative supervisor must separately refuse.
        self.assertEqual(self.sup.start(self.sup.start_ticket())[0],409)
        self.assertEqual(self.api.action("start",{"start_nonce":"absent"})[0],409)
        self.assertEqual(self.bus.history,[])
        self.assertEqual(self.api.action("stop",{})[0],202)
        self.assertEqual([e[0] for e in self.bus.history],["stop"])

    def test_overspeed_and_lost_lease_dont_auto_resume(self):
        lease=self.start();self.assertEqual(self.api.action("heartbeat",{"lease":"foreign"})[0],409)
        self.assertEqual(self.api.action("heartbeat",{"lease":lease})[0],200)
        self.bus.speed[8]=-4.2;self.steps(1)
        self.assertEqual(self.api.state()["state"],"TRIPPED");self.assertIn("RR.calf",self.sup.guard.trip_reason)
        self.assertIsNone(self.sup.lease);self.assertEqual(self.api.action("heartbeat",{"lease":lease})[0],409)
        cut=len(self.bus.history);self.bus.speed[8]=0.;self.steps(160)
        self.assertTrue(all(d[0]=="maintain_stop" for d in self.bus.history[cut:]))
        self.assertEqual(self.persisted()["state"],"tripped")

    def test_missing_owner_heartbeat_expires_with_fresh_measurements(self):
        lease=self.start()
        for i in range(200):
            if i%25==0:self.assertEqual(self.api.action("heartbeat",{"lease":"other"})[0],409)
            self.steps(1)
        st=self.api.state();self.assertEqual(st["state"],"TRIPPED");self.assertIn("心跳",st["trip_reason"])
        self.assertEqual(st["telemetry"]["joints_online"],12);self.assertEqual(self.api.action("heartbeat",{"lease":lease})[0],409)
        self.assertTrue(all(all(abs(x)<=b for x,b in zip(d[1],CAP)) for d in self.bus.history if d[0]=="torque"))

    def test_stop_pending_requires_each_ack_and_reset_release(self):
        old=self.start();code,r=self.api.action("stop",{});self.assertEqual(code,202);self.assertFalse(r["confirmed"])
        self.assertFalse(self.api.state()["can_reset"]);self.assertIsNone(self.sup.lease)
        for n in range(12):
            self.bus.ack=[True]*n+[False]*(12-n);self.steps(1)
            s=self.api.state();self.assertEqual(sum(s["disable_ack"]),n)
            self.assertFalse(s["disable_confirmed"]);self.assertFalse(s["can_reset"])
            self.assertEqual(self.api.action("reset",{})[0],409)
        self.assertFalse(any(x[0]=="release" for x in self.bus.history))
        self.bus.ack=[True]*12;self.steps(1);self.assertTrue(self.api.state()["can_reset"])
        self.clock.now+=.16
        self.assertFalse(self.api.state()["can_reset"])
        self.assertEqual(self.api.action("reset",{})[0],409)
        self.steps(1);self.assertTrue(self.api.state()["can_reset"])
        self.assertEqual(self.api.action("reset",{})[0],200);self.assertTrue(self.bus.inhibited)
        self.assertEqual(self.bus.history[-1],("release",self.bus.stop_generation))
        self.assertEqual(self.persisted()["state"],"idle");self.assertFalse(self.api.state()["ready"])
        self.warm();self.assertEqual(self.api.action("heartbeat",{"lease":old})[0],409)
        self.assertEqual(sum(x[0]=="enable" for x in self.bus.history),1)

    def test_delayed_start_ticket_cannot_cross_a_stop_and_reset(self):
        nonce=self.warm();captured=threading.Event();release=threading.Event();result=[]
        original=self.sup.start
        def delayed(ticket):
            captured.set()
            if not release.wait(2):raise RuntimeError("test timeout")
            return original(ticket)
        with patch.object(self.sup,"start",side_effect=delayed):
            t=threading.Thread(target=lambda:result.append(self.api.action("start",{"start_nonce":nonce})),daemon=True)
            t.start()
            try:
                self.assertTrue(captured.wait(2))
                self.assertEqual(self.api.action("stop",{})[0],202)
                self.bus.ack=[True]*12;self.steps(2);self.assertEqual(self.api.action("reset",{})[0],200)
                self.warm()  # Board is ready again before late dispatch; the old generation must still fail.
            finally:release.set();t.join(timeout=2)
        self.assertFalse(t.is_alive());self.assertEqual(result[0][0],409);self.assertNotIn(("enable",),self.bus.history)
        self.assertEqual(self.api.action("start",{"start_nonce":nonce})[0],409)

    def test_stop_inhibits_bus_while_start_persists_under_supervisor_lock(self):
        nonce=self.warm();release=threading.Event();saving=threading.Event();out={}
        old=self.sup.persist
        def persist(*args):
            if args[0]=="active":
                saving.set()
                if not release.wait(2):raise RuntimeError("test timeout")
            return old(*args)
        def action(cmd,body):out[cmd]=self.api.action(cmd,body)
        with patch.object(self.sup,"persist",side_effect=persist):
            a=threading.Thread(target=action,args=("start",{"start_nonce":nonce}),daemon=True)
            b=threading.Thread(target=action,args=("stop",{}),daemon=True);a.start()
            try:
                self.assertTrue(saving.wait(2));b.start()
                self.assertTrue(self.bus.stop_event.wait(2))
            finally:
                release.set();a.join(2)
                if b.ident is not None:b.join(2)
        self.assertEqual(out["start"][0],409);self.assertEqual(out["stop"][0],202)
        self.assertNotIn(("enable",),self.bus.history);self.assertIsNone(self.sup.lease)
        self.assertEqual(self.persisted()["state"],"tripped")

    def test_inflight_stop_withholds_start_nonce_and_rejects_reset(self):
        nonce=self.warm();entered=threading.Event();release=threading.Event();out=[]
        old=self.sup.stop
        def suspended():
            entered.set()
            if not release.wait(2):raise RuntimeError("test timeout")
            return old()
        with patch.object(self.sup,"stop",side_effect=suspended):
            t=threading.Thread(target=lambda:out.append(self.api.action("stop",{})),daemon=True);t.start()
            try:
                self.assertTrue(entered.wait(2))
                self.assertIsNone(self.api.state()["start_nonce"])
                self.assertEqual(self.api.action("reset",{})[0],409)
                self.assertEqual(self.api.action("start",{"start_nonce":nonce})[0],409)
            finally:release.set();t.join(2)
        self.assertEqual(out[0][0],202);self.assertFalse(self.api.state()["ready"])

    def test_stop_before_reset_release_invalidates_generation(self):
        self.start();self.api.action("stop",{});self.bus.ack=[True]*12;self.steps(2)
        original=self.bus.release_stop;stop_result=[];self.bus.stop_event.clear()
        def lose_race(gen):
            t=threading.Thread(target=lambda:stop_result.append(self.api.action("stop",{})),daemon=True)
            t.start();self.racing_stop=t
            if not self.bus.stop_event.wait(2):raise RuntimeError("test timeout")
            return original(gen)
        with patch.object(self.bus,"release_stop",side_effect=lose_race):
            self.assertEqual(self.api.action("reset",{})[0],409)
        self.racing_stop.join(timeout=2);self.assertEqual(stop_result[0][0],202)
        self.steps(1);self.assertEqual(self.api.state()["state"],"TRIPPED")
        self.assertFalse(self.api.state()["disable_confirmed"]);self.assertEqual(self.persisted()["state"],"tripped")

    def test_reboot_after_active_or_latched_never_restarts(self):
        old=self.start();self.assertEqual(self.persisted()["state"],"active")
        self.construct();self.assertEqual(self.sup.guard.state,"TRIPPED");self.steps(2)
        self.assertEqual(self.bus.history[0][0],"stop");self.assertFalse(self.api.state()["ready"])
        self.assertEqual(self.api.action("heartbeat",{"lease":old})[0],409)
        self.assertFalse(any(d[0] in ("torque","enable") for d in self.bus.history))
        self.bus.ack=[True]*12;self.steps(1);self.assertEqual(self.api.action("reset",{})[0],200)
        self.construct();self.warm();self.assertEqual(self.api.state()["state"],"IDLE");self.assertEqual(self.bus.history,[])
        self.api.action("stop",{});self.construct();self.steps(3)
        self.assertEqual(self.api.state()["state"],"TRIPPED");self.assertEqual(self.persisted()["state"],"tripped")

    def test_http_operator_boundaries_and_old_nonce(self):
        nonce=self.warm()
        def req(origin,csrf):
            h=LocalHTTP(self.api,"/api/control/start",{"start_nonce":nonce},origin,csrf);server.HTTP.do_POST(h)
            return h.result
        self.assertEqual(req("https://fixture.local:8443",None)[0],403)
        self.assertEqual(req("http://fixture.local:8443",self.api.csrf)[0],403)
        h=LocalHTTP(self.api,"/api/control/state",{});del h.headers["Authorization"];server.HTTP.do_GET(h)
        self.assertEqual(h.result[0],401);self.assertEqual(self.bus.history,[])
        self.steps(620);self.assertTrue(self.api.state()["ready"]);self.assertEqual(req("https://fixture.local:8443",self.api.csrf)[0],409)
        self.assertEqual(self.bus.history,[])

if __name__=="__main__":unittest.main()

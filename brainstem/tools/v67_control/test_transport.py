"""Deterministic RS02 wire and failure-path tests. No CAN, UART, board or network."""
import math
from pathlib import Path
import socket
import struct
import sys
import threading
import time
import unittest
from collections import deque
from types import SimpleNamespace
from unittest.mock import patch

TOOLS=Path(__file__).absolute().parents[1]
sys.path.insert(0,str(TOOLS))
from v67_control import transport as m

CAL=TOOLS.parent/"deploy"/"v67-calibration.json"


class Bus:
    def __init__(self):
        self.frames=[]; self.inbox=deque(); self.hook=None; self.closed=False
    def send(self,raw):
        self.frames.append(raw)
        if self.hook:self.hook(raw)
        return len(raw)
    def recvmsg(self,*_):
        if not self.inbox: raise BlockingIOError
        raw,stamp=self.inbox.popleft()
        return raw,[stamp],0,None
    def close(self):self.closed=True


def packet(mid,kind,data,hi=0,dest=m.HOST):
    return m.FRAME.pack(0x80000000 | kind<<24 | hi<<16 | mid<<8 | dest,8,data)

def feedback(mid,status,fault=0,temp=312,dest=m.HOST):
    return packet(mid,2,struct.pack(">4H",0x8000,0x8000,0x8000,temp),status<<6|fault,dest)

def param(mid,key,val):
    fmt="<HHI" if key in (m.TIMEOUT,m.RUN_MODE) else "<HHf"
    return packet(mid,17,struct.pack(fmt,key,0,val))

def kind(raw):return (m.FRAME.unpack(raw)[0]>>24)&31

def addr(raw):return m.FRAME.unpack(raw)[0]&255


class TransportTests(unittest.TestCase):
    def setUp(self):
        self.now=135.; self.recent=self.now-.001
        imu=SimpleNamespace(latest=lambda:(self.now,(0.,0.,0.),(0.,0.,-1.)),source="test HI91")
        self.t=m.Transport(CAL,imu=imu)
        self.t.commission=SimpleNamespace(ready=True,calibration_sha256=self.t.calibration_sha256,
                                          timeout_ms=75.,timeout_by_axis_ms=(50.,)*12)
        self.t._clock=lambda:self.now
        self.t._next_check=math.inf
        self.buses={key:Bus() for key in m.ACTIVE}
        self.t.sockets=dict(self.buses); self.t.bus_names={key:"test"+key for key in self.buses}
        a=patch.object(m,"rx_time",lambda anc:anc[0]); a.start(); self.addCleanup(a.stop)
        a=patch.object(socket,"CMSG_SPACE",lambda n:n+16,create=True); a.start(); self.addCleanup(a.stop)
    def inject(self,i,frame,stamp=None):
        spi,_=m.LAYOUT[i]
        self.buses[spi].inbox.append((frame,self.now-.0001 if stamp is None else stamp))
    def statuses(self,state=0,ids=range(12),stamp=None):
        for i in ids:self.inject(i,feedback(m.LAYOUT[i][1],state),stamp)
    def seed(self,status=0):
        for i,axis in enumerate(self.t.cal.joints):
            for k,v in ((m.POS,axis.raw_ref_rad+.1),(m.VEL,.4),(m.VBUS,48.),(m.RUN_MODE,0),(m.TIMEOUT,1000)):
                self.inject(i,param(axis.motor_id,k,v))
        if status is not None:self.statuses(status)
        return self.t.sample()
    def frames(self):
        return [raw for bus in self.buses.values() for raw in bus.frames]
    def clear(self):
        for bus in self.buses.values():bus.frames.clear()
    def arm(self):
        self.seed(); self.clear()
        self.t.authorize_start(self.t.stop_generation); self.t.enable()
        self.assertEqual([kind(x) for x in self.frames()],[3]*12)
    def active(self):
        self.arm(); self.now+=.005; self.statuses(2); self.t.sample(); self.clear()
    def test_layout_read_only_and_units(self):
        result=self.seed(status=None)
        self.assertEqual(set(kind(x) for x in self.frames()),{17})
        self.assertIsNone(result["enabled"][5])
        self.assertEqual(result["transport_blockers"],[])
        self.assertEqual(m.LAYOUT,(("spi1.1",1),("spi1.1",2),("spi1.1",3),("spi1.1",4),("spi1.1",5),("spi1.1",6),
                                    ("spi4.0",1),("spi4.0",2),("spi4.0",3),("spi4.1",1),("spi4.1",2),("spi4.1",3)))
        for i,a in enumerate(self.t.cal.joints):
            self.assertAlmostEqual(result["raw_mech_rad"][i],a.raw_ref_rad+.1,places=5)
            self.assertAlmostEqual(result["q_rad"][i],a.model_ref_rad+.1*a.sign/a.ratio,places=5)
            self.assertAlmostEqual(result["dq_rad_s"][i],.4*a.sign/a.ratio,places=5)
        self.t.authorize_start(0); self.clear()
        with self.assertRaises(m.Inhibited):self.t.enable()
        self.t.close()
        self.assertEqual(self.frames(),[])
    def test_uncalibrated_raw_still_displayed_and_stop_works(self):
        self.t.cal=None; self.inject(9,param(1,m.POS,-10.)); s=self.t.sample()
        self.assertEqual(s["raw_mech_rad"][9],-10.); self.assertIsNone(s["q_rad"][9])
        with self.assertRaises(m.Inhibited):self.t.authorize_start(0)
        self.t.sockets.pop("spi4.0");self.clear();self.t.request_stop()
        self.assertEqual([kind(x) for x in self.frames()],[4]*9)
        self.assertTrue(all(m.FRAME.unpack(x)[2]==bytes(8) for x in self.frames()))
    def test_timeout_mode_and_ownership(self):
        s=self.seed();self.inject(0,param(1,m.TIMEOUT,1200));self.inject(1,param(2,m.RUN_MODE,3))
        self.inject(11,m.read_frame("spi4.1",3,m.POS)); s=self.t.sample()
        self.assertTrue(any("运控" in r for r in s["transport_blockers"]))
        self.assertTrue(any("超时" in r for r in s["transport_blockers"]))
        self.assertTrue(any("其他" in r for r in s["transport_blockers"]))
        self.t.authorize_start(0);self.clear()
        with self.assertRaises(m.Inhibited):self.t.enable()
        self.assertFalse(self.frames())
    def test_no_early_torque_rolls_back(self):
        self.arm(); self.clear()
        with self.assertRaises(m.Inhibited):self.t.send_torque([0.]*12)
        self.assertEqual(set(kind(x) for x in self.frames()),{4})
    def test_torque_correct_envelope_and_batch_validation(self):
        self.active();out=tuple((-1)**i*x for i,x in enumerate(m.CAP));self.t.send_torque(out)
        self.assertEqual(len(self.frames()),12)
        for a,request in zip(self.t.cal.joints,out):
            raw=next(x for x in self.buses[a.spi].frames if addr(x)==a.motor_id)
            aid,dlc,data=m.FRAME.unpack(raw)
            self.assertEqual(kind(raw),1); self.assertEqual(dlc,8)
            self.assertEqual(struct.unpack(">4H",data),(32768,32768,0,0))
            torque=(((aid>>8)&65535)*34./65535.-17.)
            self.assertLessEqual(abs(a.joint_torque(torque)),abs(request)+1e-10)
            self.assertAlmostEqual(a.joint_torque(torque),request,delta=.0011)
        self.clear()
        with self.assertRaises(ValueError):self.t.send_torque([0.]*11+[math.nan])
        self.assertEqual([kind(x) for x in self.frames()],[4]*12)
    def test_stop_must_be_confirmed_by_each_fresh_current_drive(self):
        self.seed();self.clear(); self.t.request_stop(); self.clear()
        self.statuses(0,stamp=self.now-.001);s=self.t.sample()
        self.assertFalse(any(s["disable_ack"]));self.assertFalse(s["stop_confirmed"])
        self.now+=.060;self.statuses(0,range(11))
        self.inject(11,feedback(3,0,dest=255)); s=self.t.sample()
        self.assertFalse(s["stop_confirmed"]);self.assertEqual(sum(s["disable_ack"]),11)
        self.assertEqual([kind(x) for x in self.frames()],[4]);self.assertEqual(addr(self.frames()[0]),3)
        self.now+=.002;self.inject(11,feedback(3,0));s=self.t.sample()
        self.assertTrue(s["stop_confirmed"]);self.assertFalse(s["stop_pending"])
        self.now+=.12;s=self.t.sample()
        self.assertFalse(s["stop_confirmed"]);self.t.maintain_stop()
        self.assertTrue(self.t._stop_pending)
        with self.assertRaises(m.Inhibited):self.t.authorize_start(0)
    def test_no_reads_while_one_axis_pending_or_after_confirmations_expire(self):
        self.seed();self.t.request_stop();self.clear()
        for j in range(50):
            self.now+=.005;self.statuses(0,range(11));s=self.t.sample()
        self.assertFalse(s["stop_confirmed"]); self.assertEqual({kind(x) for x in self.frames()},{4})
        self.now+=.002;self.statuses(0);self.assertTrue(self.t.sample()["stop_confirmed"])
        self.clear();self.now+=.11;self.assertFalse(self.t.sample()["stop_confirmed"])
        self.assertEqual({kind(x) for x in self.frames()},{4})
        self.now+=.003;self.statuses(0);self.assertTrue(self.t.sample()["stop_confirmed"])
        with self.assertRaises(m.Inhibited):self.t.release_stop(0)
        self.clear();self.t.release_stop(self.t.stop_generation)
        self.assertFalse(self.frames()); self.now+=.11;self.t.sample()
        self.assertEqual({kind(x) for x in self.frames()},{17})
    def test_foreign_control_or_bus_error_cancels_active_or_stop_confirmation(self):
        self.active();self.inject(0,m.enable_frame(*m.LAYOUT[0])); s=self.t.sample()
        self.assertEqual(set(kind(x) for x in self.frames()),{4});self.assertTrue(s["stop_pending"])
        self.now+=.005;self.statuses(0);self.assertTrue(self.t.sample()["stop_confirmed"])
        self.inject(0,feedback(1,2,dest=0x08));s=self.t.sample()
        self.assertFalse(s["stop_confirmed"]);self.assertFalse(s["disable_ack"][0])
        self.now+=.005;self.statuses(0);self.t.sample()
        self.inject(6,m.FRAME.pack(0x20000040,8,bytes(8)));s=self.t.sample()
        self.assertFalse(s["disable_ack"][6]);self.assertTrue(any("CAN" in x for x in s["transport_blockers"]))
    def test_single_overspeed_frame_before_normal_frame_is_preserved(self):
        self.active();self.inject(8,param(3,m.VEL,-100.));self.inject(8,param(3,m.VEL,0.))
        s=self.t.sample()
        self.assertTrue(s["stop_pending"]);self.assertTrue(any("速度超限" in x for x in s["transport_blockers"]))
        self.assertEqual([kind(x) for x in self.frames()],[4]*12)
    def test_report_only_overspeed_trips_without_waiting_for_mechvel(self):
        self.active();self.now+=.001
        self.inject(3,packet(4,24,struct.pack(">4H",32768,65535,32768,350),2<<6))
        self.inject(3,feedback(4,2)); s=self.t.sample()
        self.assertTrue(s["stop_pending"]);self.assertTrue(any("速度超限" in x for x in s["transport_blockers"]))
    def test_brief_drive_fault_before_benign_frame_is_preserved(self):
        self.active();self.inject(2,feedback(3,2,fault=2));self.inject(2,feedback(3,2))
        s=self.t.sample()
        self.assertTrue(s["stop_pending"]);self.assertEqual([kind(x) for x in self.frames()],[4]*12)
    def test_fault_latched_and_firmware_reply_ignored(self):
        self.seed(); self.inject(0,packet(1,21,struct.pack("<II",8,4)))
        self.inject(1,packet(2,2,b"\x00\xc4\x56"+bytes(5),2<<6));s=self.t.sample()
        self.assertEqual(s["fault"][0],12); self.assertFalse(s["enabled"][1])
        self.t.authorize_start(0);self.clear()
        with self.assertRaises(m.Inhibited):self.t.enable()
        self.assertEqual(self.frames(),[])
    def test_stale_intent_cannot_pass_concurrent_stop(self):
        self.seed();acquired=threading.Event(); done=threading.Event(); old=self.t.stop_generation
        def stop():
            acquired.set(); self.t.request_stop(); done.set()
        with self.t._mu:
            t=threading.Thread(target=stop); t.start(); acquired.wait(1)
            end=time.monotonic()+1
            while self.t.stop_generation==old and time.monotonic()<end:time.sleep(.001)
            with self.assertRaises(m.Inhibited):self.t.authorize_start(old)
            self.assertFalse(done.is_set())
        t.join(1);self.assertTrue(done.is_set())
    def test_telemetry_read_poll_cadence(self):
        for _ in range(24):
            self.t.sample();self.now+=.005
        for spi,ids in m.ACTIVE.items():
            for mid in ids:
                regs=[struct.unpack_from("<H",m.FRAME.unpack(x)[2])[0] for x in self.buses[spi].frames if addr(x)==mid]
                self.assertEqual(regs.count(m.POS),4);self.assertEqual(regs.count(m.VEL),4)
                self.assertEqual(regs.count(m.TIMEOUT),1);self.assertEqual(regs.count(m.RUN_MODE),1)
    def test_failed_imus_or_stale_packets_never_arm(self):
        self.seed();self.clear();self.t.imu.latest=lambda:None;self.now+=.16;self.t.sample()
        self.t.authorize_start(0)
        with self.assertRaises(m.Inhibited):self.t.enable()
        self.assertNotIn(3,[kind(x) for x in self.frames()])

if __name__=="__main__":unittest.main()

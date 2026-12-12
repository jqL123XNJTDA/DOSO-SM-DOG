"""Configuration tests with virtual CAN clocks, motors and sockets. Never connects to any device."""
import contextlib
from collections import Counter, deque
import importlib.util
from pathlib import Path
import socket
import struct
import sys
import types
import unittest
from unittest.mock import patch

spec=importlib.util.spec_from_file_location("rs02_setup_under_test",Path(__file__).with_name("rs02_setup.py"))
m=importlib.util.module_from_spec(spec)
with (contextlib.nullcontext() if importlib.util.find_spec("fcntl") is not None else
      patch.dict(sys.modules,{"fcntl":types.ModuleType("fcntl")})):
    spec.loader.exec_module(m)


class Wire:
    def __init__(self,sim,spi):
        self.sim=sim;self.spi=spi;self.queue=deque()
    def emit(self,kind,mid,payload,mode=0,fault=0,delay=0.,dst=m.HOST):
        addr=0x80000000 | kind<<24 | mode<<22 | fault<<16 | mid<<8 | dst
        nans=round((self.sim.t-delay)*10**9)
        self.queue.append((m.PACK.pack(addr,8,payload),[(socket.SOL_SOCKET,m.SO_NS,m.TS.pack(*divmod(nans,10**9)))],0,None))
    def recvmsg(self,*_):
        if not self.queue:raise BlockingIOError()
        return self.queue.popleft()
    def send(self,raw):
        self.sim.t+=.0002  # drive reply follows host TX on the simulated wire
        addr,dlc,data=m.PACK.unpack(raw);kind=(addr>>24)&31;mid=addr&255
        assert addr>>29==4 and (addr>>8)&65535==0xfd and mid in m.IDS[self.spi] and dlc==8
        axis=(self.spi,mid)
        self.sim.sent.append((axis,kind,data,self.sim.t))
        if kind==24:
            assert data==bytes.fromhex("0102030405060100")
            if axis not in self.sim.ignore_report:self.sim.stream.add(axis)
        elif kind==17:
            assert data==bytes.fromhex("2870000000000000")
            if axis not in self.sim.ignore_read:self.emit(17,mid,struct.pack("<HHI",0x7028,0,self.sim.ticks[axis]))
        elif kind==18:
            assert data==bytes.fromhex("28700000d0070000")
            if axis not in self.sim.ignore_write:self.sim.ticks[axis]=2000
            self.emit(2,mid,bytes(8),self.sim.modes[axis])
        else:raise AssertionError("unexpected frame type "+str(kind))
        return len(raw)


class Sim:
    """Queue periodic reports through the real pump() parser after each virtual time step."""
    def __init__(self,stream=True):
        self.t=100.; self.ticks=dict.fromkeys(m.AXES,0); self.modes=dict.fromkeys(m.AXES,0)
        self.stream=set(m.AXES if stream else [])
        self.ignore_report=set();self.ignore_read=set();self.ignore_write=set()
        self.sent=[];self.sockets={spi:Wire(self,spi) for spi in m.IDS}
        self.last=self.t;self.stop_reply=False;self.extra=None
    def select(self,read,_w,_e,timeout):
        self.t+=min(.010,max(.000001,timeout))
        if self.t-self.last>=.009:
            self.last=self.t
            for a in m.AXES:
                spi,i=a; s=self.sockets[spi]
                if a in self.stream:s.emit(24,i,bytes(8),self.modes[a])
                if self.stop_reply:
                    s.queue.append((m.PACK.pack(0x84000000 | m.HOST<<8 | i,8,bytes(8)),[(socket.SOL_SOCKET,m.SO_NS,m.TS.pack(*divmod(round(self.t*10**9),10**9)))],0,None))
                    s.emit(2,i,bytes(8),self.modes[a])
            if self.extra:self.extra()
        return [s for s in read if s.queue],[],[]
    def capture(self,stage):
        c=m.Capture.__new__(m.Capture)
        c.stage=stage;c.socks=self.sockets;c.rx={s:spi for spi,s in self.sockets.items()}
        c.tx=Counter();c.kinds=Counter();c.latest={};c.start=self.t
        c.feedback={a:deque(maxlen=4096) for a in m.AXES};c.replies={};c.last_cmd={}
        c.addresses=Counter();c.explicit_stops=Counter();c.check=lambda:None;c.block="IDLE"
        return c
    @contextlib.contextmanager
    def active(self):
        with contextlib.ExitStack() as stack:
            stack.enter_context(patch.object(m.time,"monotonic",lambda:self.t))
            stack.enter_context(patch.object(m.time,"time_ns",lambda:round(self.t*10**9)))
            stack.enter_context(patch.object(m.select,"select",self.select))
            stack.enter_context(patch.object(m,"board",lambda:dict(state="IDLE",ready=False,active=False,
                commissioned=False,disable_confirmed=False,stop_pending=False,can_reset=False,reasons=[],
                telemetry=dict(joints_online=12,drive_timeout_ticks=[self.ticks[a] for a in m.AXES],
                               enabled=[False if a in self.stream else None for a in m.AXES],faults=[0]*12))))
            for name,value in (("MSG_TRUNC",32),("MSG_CTRUNC",8),("CMSG_SPACE",lambda n:n+16)):
                if not hasattr(socket,name):stack.enter_context(patch.object(socket,name,value,create=True))
            yield


class SetupTests(unittest.TestCase):
    def test_encoder_and_stage_allowlists(self):
        sim=Sim(); axis=m.AXES[0]
        for op,kind,expected in (("read",17,"2870000000000000"),("report",24,"0102030405060100"),("watchdog",18,"28700000d0070000")):
            for spi,i in m.AXES:
                addr,dlc,body=m.PACK.unpack(m.frame((spi,i),op))
                self.assertEqual((addr,dlc,body),(0x80000000 | kind<<24 | 0xfd<<8 | i,8,bytes.fromhex(expected)))
        for op in ("enable","stop","torque","save","zero","mode","read_position","other"):
            with self.assertRaises(ValueError):m.frame(axis,op)
        for axis_bad in (("spi1.0",1),("spi1.1",0),("spi1.1",7),("spi4.0",4),("spi4.1",255)):
            with self.assertRaises(ValueError):m.frame(axis_bad,"report")
        for stage,forbid in (("inspect",m.KINDS),("verify",("report","watchdog")),("watchdog",("report",)),("report",("read","watchdog"))):
            for op in forbid:
                with self.assertRaises(ValueError):sim.capture(stage).send(axis,op)
        self.assertFalse(sim.sent)

    def test_enable_telemetry_only_then_check(self):
        s=Sim(False)
        with s.active(): info=m.run(s.capture("report"))
        self.assertEqual(set(s.stream),set(m.AXES));self.assertEqual(info["tx"],{"report":12})
        self.assertEqual([a for a,k,_,_ in s.sent if k==24],m.AXES)
        self.assertTrue(all(r["reset"] and r["periodic"]>3 for r in info["rows"]))
        s.sent.clear()
        with s.active():self.assertEqual(m.run(s.capture("report"))["tx"],{})

    def test_position_or_stop_reply_is_not_repeated_reset(self):
        for kind in ("position","single_stop","one_reset"):
            s=Sim(False)
            if kind=="single_stop":s.stop_reply=True
            elif kind=="position":
                s.extra=lambda:[s.sockets[spi].emit(17,i,struct.pack("<HHf",0x7019,0,.5)) for spi,i in m.AXES]
            else:
                for spi,i in m.AXES:s.sockets[spi].emit(2,i,bytes(8))
            with s.active(), self.assertRaisesRegex(RuntimeError,"12 fresh periodic"):
                m.run(s.capture("watchdog"))
            self.assertFalse(s.sent)

    def test_only_resets_allow_writes(self):
        for mode in (1,2,3):
            s=Sim();s.modes[m.AXES[-1]]=mode
            with s.active(), self.assertRaisesRegex(RuntimeError,"not fault-free RESET"):m.run(s.capture("watchdog"))
            self.assertFalse(s.sent)
        s=Sim();s.stream.remove(m.AXES[-1])
        with s.active(), self.assertRaisesRegex(RuntimeError,"12 fresh periodic"):m.run(s.capture("watchdog"))
        self.assertFalse(s.sent)

    def test_writes_only_zero_and_reads_again(self):
        s=Sim();s.ticks[m.AXES[0]]=1000;s.ticks[m.AXES[1]]=100
        with s.active(): info=m.run(s.capture("watchdog"))
        self.assertEqual(info["tx"],{"read":22,"watchdog":10})
        for axis in m.AXES:
            kinds=[k for a,k,_,_ in s.sent if a==axis]
            self.assertEqual(kinds,[17] if axis in m.AXES[:2] else [17,18,17])
        self.assertEqual(s.ticks[m.AXES[0]],1000);self.assertEqual(s.ticks[m.AXES[1]],100)
        s.sent.clear()
        with s.active(): verify=m.run(s.capture("verify"))
        self.assertTrue(verify["watchdog_readback_pass"] and verify["continuous_reset_pass"])
        self.assertEqual(verify["tx"],{"read":12})

    def test_readback_failure_and_bad_existing_value(self):
        a=m.AXES[0]
        for old in (1,2001):
            s=Sim();s.ticks[a]=old
            with s.active(),self.assertRaisesRegex(RuntimeError,"retained"):m.run(s.capture("watchdog"))
            self.assertEqual([k for _,k,_,_ in s.sent],[17]);self.assertEqual(s.ticks[a],old)
        s=Sim();s.ignore_write.add(a)
        with s.active(),self.assertRaisesRegex(RuntimeError,"did not read back"):m.run(s.capture("watchdog"))
        self.assertEqual([k for _,k,_,_ in s.sent],[17,18,17])
        s=Sim();s.ignore_read.add(a)
        with s.active(),self.assertRaisesRegex(RuntimeError,"no fresh watchdog"):m.run(s.capture("watchdog"))
        self.assertEqual([k for _,k,_,_ in s.sent],[17]*3)

    def test_verify_categories_independent(self):
        s=Sim(False);s.ticks=dict.fromkeys(m.AXES,2000)
        with s.active():r=m.run(s.capture("verify"))
        self.assertTrue(r["watchdog_readback_pass"]);self.assertFalse(r["continuous_reset_pass"])
        s=Sim()
        with s.active():r=m.run(s.capture("verify"))
        self.assertFalse(r["watchdog_readback_pass"]);self.assertTrue(r["continuous_reset_pass"])

if __name__=="__main__":unittest.main()

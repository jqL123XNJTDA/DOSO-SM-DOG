"""V67-only, single control-loop SocketCAN transport. Opening and sampling are read-only.

Matches hal/src/robostride.rs. RS02_Manual_261023, pp. 22, 38: 0x7028 nonzero
is the communication watchdog, 20000 ticks/s. This module reads/validates it,
never changes motor mode, parameters, reporting, zero, protocol or flash.
"""
import hashlib
import json
import math
from pathlib import Path
import select
import socket
import struct
import threading
import time

from lope12_calibration import Calibration
from v67_shadow_capture import ACTIVE, FRAME, NS, TS, link_name, rx_time
from .guard import CAP, MAX_SPEED

HOST = 0xfd
POS, VEL, VBUS, RUN_MODE, TIMEOUT = 0x7019, 0x701b, 0x701c, 0x7005, 0x7028
KEYS = (POS, VEL, VBUS, RUN_MODE, TIMEOUT)
LAYOUT = tuple((spi, first + j) for spi,first in (
    ("spi1.1",1),("spi1.1",4),("spi4.0",1),("spi4.1",1)) for j in range(3))
INDEX = {v:i for i,v in enumerate(LAYOUT)}
MODE_STALE = 5.0
FAST_STALE = .50
STOP_RETRY = .05
CMD_DATA = struct.pack(">4H", 32768,32768,0,0)  # zero position, velocity, Kp and Kd


class Inhibited(RuntimeError):
    pass


def wire(spi, mid, kind, field, data):
    if (spi,mid) not in INDEX or len(data)!=8 or not 0<=field<=65535:
        raise ValueError("invalid V67 CAN address or frame")
    return FRAME.pack(0x80000000 | kind<<24 | field<<8 | mid,8,data)


def read_frame(spi,mid,key):
    if key not in KEYS: raise ValueError("register not allowed")
    return wire(spi,mid,17,HOST,struct.pack("<H6x",key))


def stop_frame(spi,mid):
    return wire(spi,mid,4,HOST,b"\0"*8)  # data[0]=0: do not clear faults


def enable_frame(spi,mid):
    return wire(spi,mid,3,HOST,b"\0"*8)


def torque_frame(axis,tau):
    spi,mid=axis.spi,axis.motor_id
    idx=INDEX[spi,mid]
    if axis.index!=idx or type(tau) not in (int,float) or not math.isfinite(tau) or abs(tau)>CAP[idx]:
        raise ValueError("invalid or out-of-envelope joint torque")
    motor=axis.motor_torque(tau)
    if not math.isfinite(motor) or abs(motor)>17:
        raise ValueError("invalid RS02 output-shaft torque")
    # Round towards the centre at either edge of the software limit. One LSB
    # of a bipolar 16-bit protocol cannot represent zero exactly.
    quant=int(math.floor((motor+17.)*65535./34.+.5))
    motor_cap=CAP[idx]/axis.ratio
    quant=min(int(math.floor((17.+motor_cap)*65535./34.)),
              max(int(math.ceil((17.-motor_cap)*65535./34.)), quant))
    return wire(spi,mid,1,quant,CMD_DATA)


def decode(spi,raw):
    if len(raw)!=FRAME.size: return None
    addr,dlc,data=FRAME.unpack(raw)
    if addr>>29!=4 or dlc!=8: return None  # ordinary extended 8-byte CAN only
    kind=(addr>>24)&31; dest=addr&255; src=(addr>>8)&255
    if (spi,src) not in INDEX or dest not in (HOST,0xff): return None
    i=INDEX[spi,src]
    if kind==17 and dest==HOST:
        key,pad=struct.unpack_from("<HH",data)
        if key not in KEYS or pad!=0: return None
        if addr>>16 & 255: return ("bad_param",i,key,None)
        if key==RUN_MODE: val=data[4]
        elif key==TIMEOUT: val=struct.unpack_from("<I",data,4)[0]
        else: val=struct.unpack_from("<f",data,4)[0]
        if not math.isfinite(val): return ("bad_param",i,key,None)
        return ("param",i,key,val)
    if kind in (2,24):
        if kind==2 and data[:3]==b"\0\xc4V": return None  # firmware response is not motion/temperature
        status=(addr>>22)&3; fault=(addr>>16)&63
        pos,vel,tau,temp=struct.unpack(">4H",data)
        return ("feedback",i,status,fault,temp/10.,dest,vel*88./65535.-44.,pos*(8.*math.pi)/65535.-4.*math.pi)
    if kind==21:
        fault,warn=struct.unpack("<II",data)
        return ("fault",i,fault,warn)
    return None


def _valid_stamp(ts,now,max_age):
    return ts is not None and 0<=now-ts<=max_age


class Transport:
    """One synchronous sampling/control thread; request_stop() can be called by a different thread."""
    def __init__(self,calibration,*,commission=None,imu=None):
        self._cal_file=Path(calibration)
        self.calibration_error=""
        self.calibration_sha256=""
        self.cal=None
        self._load_calibration()
        self.commission=commission
        self.imu=imu; self._owns_imu=imu is None
        self.sockets={}; self.bus_names={}; self._ifindex={}; self.io_errors={}
        self._opened=False; self._mu=threading.RLock()
        self._intent=threading.Lock(); self._stop_calls=0
        self._inhibit=threading.Event(); self._inhibit.set()
        self.stop_generation=0; self._stop_pending=False; self._stop_issued=False
        self._stop_sent=[None]*12; self._stop_ack=[False]*12; self._next_stop=0.
        self._armed=False; self._authorized=False; self._enable_sent=[None]*12
        self._seen_enabled=[False]*12; self._last_hazard=None
        self._regs=[{} for _ in LAYOUT]; self._statuses=[None]*12
        self._pos_offset=[None]*12
        self._fault21=[0]*12; self._warnings=[0]*12
        self._wanted_stop=False; self._last_sample=None
        self._other_read={}; self._other_control={}; self._next_check=0.
        self._next_request=0.; self._slot=0; self._slow=0
        self._last_poll_error=0.; self._clock=time.monotonic

    def _load_calibration(self):
        try:
            blob=self._cal_file.read_bytes()
            self.cal=Calibration(json.loads(blob))
            self.calibration_sha256=hashlib.sha256(blob).hexdigest()
        except (OSError,ValueError,TypeError,KeyError,OverflowError,AttributeError) as exc:
            self.calibration_error=str(exc)

    def open(self):
        if self._opened: return self
        self._opened=True
        self._check_links()
        if self._owns_imu:
            from v67_shadow_imu import ImuInput
            self.imu=ImuInput()
            self.imu.__enter__()
        return self

    def _check_links(self):
        for spi in ACTIVE:
            try:
                name=link_name(spi)
                if not int((Path("/sys/class/net")/name/"flags").read_text().strip(),16)&1:
                    raise OSError("interface is down")
                identity=int((Path("/sys/bus/spi/devices")/spi/"net"/name/"ifindex").read_text())
                if self.bus_names.get(spi)==name and self._ifindex.get(spi)==identity and spi in self.sockets: continue
                if spi in self.sockets:
                    # Never silently reuse a control session across netdev replacement.
                    self.io_errors[spi]="interface changed"
                    self._wanted_stop |= self._armed
                    self.sockets.pop(spi).close()
                    self._invalidate_bus(spi)
                sock=socket.socket(socket.AF_CAN,socket.SOCK_RAW,socket.CAN_RAW)
                try:
                    sock.setsockopt(socket.SOL_SOCKET,NS,1)
                    sock.setsockopt(socket.SOL_CAN_RAW,getattr(socket,"CAN_RAW_RECV_OWN_MSGS",4),0)
                    # BUSOFF, controller state, restarted. Link failure never
                    # constitutes a motor reset acknowledgement.
                    sock.setsockopt(socket.SOL_CAN_RAW,getattr(socket,"CAN_RAW_ERR_FILTER",2),
                                    struct.pack("=I",0x40|0x04|0x100))
                    sock.bind((name,)); sock.setblocking(False)
                except BaseException: sock.close(); raise
                self.sockets[spi]=sock; self.bus_names[spi]=name; self._ifindex[spi]=identity
                self.io_errors.pop(spi,None)
            except (OSError,ValueError,RuntimeError) as exc:
                self.io_errors[spi]=str(exc)
                if spi in self.sockets:
                    self.sockets.pop(spi).close(); self.bus_names.pop(spi,None)
                    self._wanted_stop |= self._armed
                    self._invalidate_bus(spi)
                for i,(b,_) in enumerate(LAYOUT):
                    if b==spi: self._regs[i].clear(); self._statuses[i]=None

    def _send(self,spi,frame):
        sock=self.sockets.get(spi)
        if sock is None: raise OSError("no interface "+spi)
        for _ in range(4):
            try:
                if sock.send(frame)!=FRAME.size: raise OSError("short CAN write")
                return
            except (BlockingIOError, OSError) as exc:
                if getattr(exc,"errno",None) in (11,105):
                    select.select([],[sock],[],.004)
                    continue
                raise
        raise BlockingIOError(11,"CAN tx queue busy "+spi)

    def _drain(self):
        for spi,sock in tuple(self.sockets.items()):
            for _ in range(192):
                try:
                    raw,anc,flags,_=sock.recvmsg(FRAME.size,socket.CMSG_SPACE(TS.size))
                except BlockingIOError: break
                except OSError as exc:
                    self.io_errors[spi]=str(exc); self._wanted_stop|=self._armed
                    break
                if flags & (socket.MSG_CTRUNC|socket.MSG_TRUNC): continue
                stamp=rx_time(anc)
                if stamp is None or len(raw)!=FRAME.size: continue
                addr,dlc,_=FRAME.unpack(raw)
                if addr & 0x20000000:
                    self._last_poll_error=self._clock()
                    self._wanted_stop|=self._armed
                    self._invalidate_bus(spi)
                    continue
                kind=(addr>>24)&31; dest=addr&255; src=(addr>>8)&255
                if addr>>29==4 and ((spi,dest) in INDEX or dest==255):
                    # Own transmissions never loop back to this socket. Reads
                    # from another process can mask the RS02 CAN watchdog.
                    if kind in (0,17) and (dest!=255 or (spi,src) not in INDEX):
                        self._other_read[spi]=stamp
                        self._wanted_stop|=self._armed
                    elif kind in (1,3,4,5,6,7,18,22,23,25,26) or (kind==24 and (spi,dest) in INDEX):
                        self._other_control[spi]=stamp
                        self._wanted_stop|=self._armed
                        self._invalidate_bus(spi)
                if addr>>29==4 and kind in (2,21,24) and (spi,src) in INDEX and dest not in (HOST,255):
                    # Feedback addressed to another master can contain positive
                    # evidence of re-enabling. Never use it to certify a stop.
                    self._other_control[spi]=stamp
                    self._wanted_stop|=self._armed
                    self._invalidate_bus(spi)
                msg=decode(spi,raw)
                if not msg: continue
                op,i=msg[:2]
                if op in ("param","bad_param"):
                    key=msg[2]
                    if op=="bad_param":
                        self._regs[i].pop(key,None)
                        if self._armed:self._hazard(i,"参数读取被驱动拒绝")
                    else:
                        self._regs[i][key]=(stamp,msg[3])
                        if self._armed and key==VEL and abs(self.cal.joints[i].velocity(msg[3]))>MAX_SPEED[i]:
                            self._hazard(i,"电机速度超限")
                elif op=="fault":
                    # A fault/event cannot be cancelled by an older benign
                    # cached status or by resetting the web guard.
                    self._fault21[i]|=msg[2]; self._warnings[i]|=msg[3]
                else:
                    _,_,status,fault,temp,dest,shaft_velocity,shaft_pos=msg
                    if self._armed and self._enable_sent[i] is not None and stamp>self._enable_sent[i]:
                        if abs(self.cal.joints[i].velocity(shaft_velocity))>MAX_SPEED[i]:
                            self._hazard(i,"状态帧速度超限")
                        if status in (1,3) or (status==0 and self._seen_enabled[i]) or fault or temp>=75.:
                            self._hazard(i,"驱动运行状态、故障位或温度异常")
                        if status==2:self._seen_enabled[i]=True
                    self._statuses[i]=(stamp,status,fault,temp)
                    # Keep multi-turn mechPos offset synced while idle; update pos/vel directly from Type 2/24 while running.
                    prev_pos=self._regs[i].get(POS)
                    if not self._armed and prev_pos is not None:
                        self._pos_offset[i]=prev_pos[1]-shaft_pos
                    elif self._armed and self._pos_offset[i] is not None:
                        est=shaft_pos+self._pos_offset[i]
                        if prev_pos is not None:
                            # Unwrap across ±4*pi boundary if needed
                            diff=est-prev_pos[1]
                            if diff>4.*math.pi: est-=8.*math.pi; self._pos_offset[i]-=8.*math.pi
                            elif diff<-4.*math.pi: est+=8.*math.pi; self._pos_offset[i]+=8.*math.pi
                        self._regs[i][POS]=(stamp,est)
                        self._regs[i][VEL]=(stamp,shaft_velocity)
                    if self._stop_issued and self._stop_sent[i] is not None and stamp>self._stop_sent[i]:
                        if status in (1,2,3):
                            self._stop_ack[i]=False
                            if self._inhibit.is_set(): self._stop_pending=True
                        elif dest==HOST: self._stop_ack[i]=True
            else:
                self._last_poll_error=self._clock()

    def _hazard(self,index,reason):
        # Preserve a short hazardous frame even if a later RX frame in this
        # same scheduler tick already looks normal.
        self._wanted_stop=True; self._last_hazard=(self._clock(),reason+"，关节序号 "+str(index+1))

    def _invalidate_bus(self,spi):
        for i,(bus,_) in enumerate(LAYOUT):
            if spi!=bus:continue
            self._stop_ack[i]=False; self._stop_sent[i]=None
            self._statuses[i]=None
        if self._stop_issued and self._inhibit.is_set(): self._stop_pending=True

    def _confirmed(self,i,now):
        s=self._statuses[i]
        return bool(self._stop_issued and self._stop_ack[i] and s and s[1]==0 and
                    _valid_stamp(s[0],now,FAST_STALE))

    def _poll(self,now):
        # While running, Type 1 torque frames already elicit Type 2 feedback with pos/vel/temp/status.
        if self._armed or self._stop_pending or self._stop_calls or now<self._next_request: return
        # Fast pos/vel across all 12 within 30 ms at a 200Hz caller rate.
        self._next_request=now+.0035
        slot=self._slot%6
        for spi,ids in ACTIVE.items():
            if spi not in self.sockets or slot>=len(ids):continue
            mid=ids[slot]
            try:
                for key in (POS,VEL):
                    if self._stop_calls:return
                    self._send(spi,read_frame(spi,mid,key))
                key=(VBUS,RUN_MODE,VBUS,TIMEOUT)[self._slow%4]
                if self._stop_calls:return
                self._send(spi,read_frame(spi,mid,key))
                self.io_errors.pop(spi,None)
            except OSError as exc:
                self.io_errors[spi]=str(exc); self._wanted_stop|=self._armed
        self._slot+=1
        if self._slot%6==0:self._slow+=1

    def _commission_ok(self):
        return self.cal is not None

    def _blockers(self,now):
        blockers=[spi+": "+v for spi,v in self.io_errors.items()]
        if self._last_hazard and _valid_stamp(self._last_hazard[0],now,1.):blockers.append(self._last_hazard[1])
        if self.calibration_error:blockers.append("标定不可读取 "+self.calibration_error)
        modes=[]
        for i,(spi,mid) in enumerate(LAYOUT):
            mode=self._regs[i].get(RUN_MODE)
            if mode and _valid_stamp(mode[0],now,MODE_STALE) and mode[1]!=0:modes.append(str(i+1))
        if modes:blockers.append("未处于运控模式0，关节序号 "+",".join(modes))
        for spi,last in self._other_control.items():
            if _valid_stamp(last,now,2.): blockers.append("检测到其他程序发送电机命令 "+spi)
        return blockers

    def sample(self,now=None):
        with self._mu:
            now=self._clock() if now is None else now
            if now>=self._next_check:
                self._next_check=now+1.; self._check_links()
            self._drain()
            if self._wanted_stop:
                self._wanted_stop=False; self.request_stop()
            if self._stop_issued and self._inhibit.is_set(): self.maintain_stop()
            self._poll(now)
            now=self._clock()  # received kernel timestamps can postdate the caller's scheduler tick
            result={k:[] for k in ("q_rad","raw_mech_rad","raw_position_stamp","dq_rad_s","position_stamp","velocity_stamp","joint_stamp",
                    "enabled","motor_status","status_stamp","temp_c","fault","vbus_v","vbus_stamp","drive_timeout_ticks","run_mode")}
            for i,regs in enumerate(self._regs):
                axis=self.cal.joints[i] if self.cal is not None else None
                p,v=regs.get(POS),regs.get(VEL); q=dq=None
                try:q=axis.position(p[1]) if p and axis else None
                except (ValueError,OverflowError):pass
                try:dq=axis.velocity(v[1]) if v and axis else None
                except (ValueError,OverflowError):pass
                sts=self._statuses[i]; volts=regs.get(VBUS)
                pos_t=p[0] if p and q is not None else None; vel_t=v[0] if v and dq is not None else None
                vals={"q_rad":q,"raw_mech_rad":p[1] if p else None,"raw_position_stamp":p[0] if p else None,
                    "dq_rad_s":dq,"position_stamp":pos_t,"velocity_stamp":vel_t,
                    "joint_stamp":min(pos_t,vel_t) if pos_t is not None and vel_t is not None else None,
                    "enabled":({0:False,2:True}.get(sts[1]) if sts else None),"motor_status":sts[1] if sts else None,
                    "status_stamp":sts[0] if sts else None,"temp_c":sts[3] if sts else None,
                    "fault":(sts[2]|self._fault21[i]|self._warnings[i]) if sts else (self._fault21[i] or self._warnings[i] or None),
                    "vbus_v":volts[1] if volts else None,"vbus_stamp":volts[0] if volts else None,
                    "run_mode":regs.get(RUN_MODE,(None,None))[1],"drive_timeout_ticks":regs.get(TIMEOUT,(None,None))[1]}
                for k,value in vals.items():result[k].append(value)
            imu=self.imu.latest() if self.imu else None
            confirmed=[self._confirmed(i,now) for i in range(12)]
            result.update(imu_stamp=imu[0] if imu else None,gyro_rad_s=list(imu[1]) if imu else None,
                gravity_body=list(imu[2]) if imu else None,imu_source=getattr(self.imu,"source","unavailable"),
                bus_names=dict(self.bus_names),transport_blockers=self._blockers(now),
                stop_confirmed=all(confirmed),disable_ack=confirmed,
                stop_pending=self._stop_pending,sample_stamp=now)
            self._last_sample=result
            return result

    def authorize_start(self,expected_generation):
        with self._mu,self._intent:
            if expected_generation!=self.stop_generation or self._stop_calls or not self._commission_ok() or self._stop_pending:
                raise Inhibited("启动请求已取消或实机验收未完成")
            self._authorized=True; self._inhibit.clear()

    def release_stop(self,expected_generation):
        """End stop retesting after explicit RESET. Sends nothing; motion stays inhibited."""
        with self._mu,self._intent:
            if expected_generation!=self.stop_generation or self._stop_calls:
                raise Inhibited("有新的失能请求")
            self._stop_issued=False; self._stop_pending=False

    def _ready(self,now,*,running):
        last=self._last_sample
        if not self._commission_ok() or not self._authorized or self._inhibit.is_set():
            raise Inhibited("实机输出已锁止")
        if not last or not _valid_stamp(last["sample_stamp"],now,.25) or self._blockers(now):
            raise Inhibited("CAN 通信或标定未就绪")
        if not _valid_stamp(last["imu_stamp"],now,FAST_STALE):
            raise Inhibited("IMU 数据过期")
        for i in range(12):
            sts=self._statuses[i]
            if (not sts or not _valid_stamp(sts[0],now,FAST_STALE) or sts[1]!=(2 if running else 0)
                    or sts[2] or self._fault21[i] or self._warnings[i] or not -30<=sts[3]<75
                    or not _valid_stamp(last["position_stamp"][i],now,FAST_STALE)):
                raise Inhibited("关节反馈或使能状态未通过检查: %d"%(i+1))
            if running and (self._enable_sent[i] is None or sts[0]<self._enable_sent[i]):
                raise Inhibited("尚未收到本次使能之后的运行状态")

    def enable(self):
        with self._mu:
            if self._armed: raise Inhibited("已经发过使能请求")
            self._ready(self._clock(),running=False)
            self._armed=True; self._stop_issued=False; self._stop_ack=[False]*12; self._seen_enabled=[False]*12
            try:
                deadline=self._clock()+.080
                for i,(spi,mid) in enumerate(LAYOUT):
                    if self._inhibit.is_set() or self._clock()>deadline:raise Inhibited("启动已取消或发送逾时")
                    self._enable_sent[i]=self._clock(); self._send(spi,enable_frame(spi,mid))
            except BaseException: self.request_stop(); raise

    def send_torque(self,torque_nm):
        with self._mu:
            try:
                if not self._armed or len(torque_nm)!=12:raise Inhibited("没有活动的12轴控制会话")
                self._ready(self._clock(),running=True)
                batch=[torque_frame(axis,t) for axis,t in zip(self.cal.joints,torque_nm)]
                deadline=self._clock()+.080
                for (spi,_),frame in zip(LAYOUT,batch):
                    if self._inhibit.is_set() or self._clock()>deadline:raise Inhibited("检测到失能请求或发送逾时")
                    try: self._send(spi,frame)
                    except BlockingIOError: pass
            except BaseException:
                if self._armed:self.request_stop()
                raise

    def request_stop(self):
        # Stop priority applies at the next individual frame even while another
        # caller holds the lock. Already queued CAN requests cannot be retracted.
        with self._intent:
            self._inhibit.set(); self.stop_generation+=1; self._stop_calls+=1
        try:
            with self._mu:
                self._authorized=self._armed=False
                if not self._stop_pending:
                    self._stop_ack=[False]*12; self._stop_sent=[None]*12
                self._stop_pending=self._stop_issued=True; self._next_stop=0.
                self.maintain_stop()
        finally:
            with self._intent: self._stop_calls-=1

    def maintain_stop(self):
        with self._mu:
            # Only callers holding a current stop latch invoke this after a
            # previously completed stop. Do not present old ACKs as current.
            if self._stop_issued and self._inhibit.is_set():
                now=self._clock()
                for i in range(12):
                    if self._stop_ack[i] and not self._confirmed(i,now):
                        self._stop_ack[i]=False; self._stop_sent[i]=None; self._stop_pending=True
            if not self._stop_pending:return
            if all(self._stop_ack):
                self._stop_pending=False
                return
            now=self._clock()
            if now<self._next_stop:return
            self._next_stop=now+STOP_RETRY
            for i,(spi,mid) in enumerate(LAYOUT):
                if self._stop_ack[i]: continue
                try:
                    t=self._clock(); self._send(spi,stop_frame(spi,mid))
                    if self._stop_sent[i] is None: self._stop_sent[i]=t
                except OSError as exc:self.io_errors[spi]=str(exc)

    def close(self):
        try:
            if self._armed or self._stop_pending:
                self.request_stop()
                end=self._clock()+.25
                while self._stop_pending and self._clock()<end:
                    self._drain(); self.maintain_stop(); time.sleep(.005)
        finally:
            self._inhibit.set(); self._authorized=False
            for sock in self.sockets.values():sock.close()
            self.sockets.clear(); self.bus_names.clear(); self._opened=False
            if self._owns_imu and self.imu is not None:self.imu.__exit__(None,None,None); self.imu=None

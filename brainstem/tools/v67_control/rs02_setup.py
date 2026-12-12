"""One-shot V67 maintenance. No enable/stop/motion/persistence/zeroing frames.

On the RK3588: python3 -B rs02_setup.py inspect|report|watchdog|verify
report only changes the status-reporting switch. watchdog only writes a disabled
0x7028 after all 12 drives have repeatedly reported fresh, fault-free Reset.
No web actions are called. The existing operator's stop latch remains in force.
"""
import base64
from collections import Counter,deque
from contextlib import ExitStack
import fcntl
import json
from pathlib import Path
import select
import socket
import ssl
import struct
import sys
import time
import urllib.request

IDS={"spi1.1":tuple(range(1,7)),"spi4.0":(1,2,3),"spi4.1":(1,2,3)}
AXES=[(s,i) for s,ids in IDS.items() for i in ids]
HOST=0xfd
PACK=struct.Struct("=IB3x8s")
SO_NS=getattr(socket,"SO_TIMESTAMPNS",35)
TS=struct.Struct("@ll")
TICKS=2000
KEY=0x7028
KINDS={"report":24,"watchdog":18,"read":17}
PAYLOAD={"report":bytes((1,2,3,4,5,6,1,0)),"watchdog":struct.pack("<HHI",KEY,0,TICKS),"read":struct.pack("<H6x",KEY)}

def frame(axis,operation):
    if axis not in AXES or operation not in PAYLOAD: raise ValueError("unsupported setup operation")
    return PACK.pack(0x80000000 | KINDS[operation]<<24 | HOST<<8 | axis[1],8,PAYLOAD[operation])

def board():
    etc=Path("/etc/doso-v67-control")
    if (etc/"commission.json").exists():raise RuntimeError("machine already commissioned")
    auth="Basic "+base64.b64encode(("operator:"+(etc/"operator.key").read_text().strip()).encode()).decode()
    req=urllib.request.Request("https://192.168.1.131:8443/api/control/state",headers={"Authorization":auth})
    with urllib.request.urlopen(req,context=ssl.create_default_context(cafile=str(etc/"cert.pem")),timeout=2) as r:
        s=json.load(r)
    if s["active"] is not False or s["ready"] is not False or s["commissioned"] is not False or s["state"] not in ("IDLE","TRIPPED"):
        raise RuntimeError("board is not inhibited")
    return s

class Capture:
    def __init__(self,stack,stage):
        self.stage=stage;self.socks={};self.rx={};self.tx=Counter();self.kinds=Counter();self.latest={}
        self.feedback={a:deque(maxlen=4096) for a in AXES};self.replies={};self.last_cmd={}
        self.addresses=Counter();self.explicit_stops=Counter();self.start=time.monotonic()
        self.block=board()["state"]
        for spi in IDS:
            nets=list((Path("/sys/bus/spi/devices")/spi/"net").iterdir())
            if len(nets)!=1:raise ValueError("ambiguous interface "+spi)
            name=nets[0].name
            if not int((nets[0]/"flags").read_text().strip(),16)&1:raise ValueError("interface down "+spi)
            s=stack.enter_context(socket.socket(socket.AF_CAN,socket.SOCK_RAW,socket.CAN_RAW))
            s.setsockopt(socket.SOL_SOCKET,SO_NS,1)
            s.setsockopt(socket.SOL_CAN_RAW,getattr(socket,"CAN_RAW_ERR_FILTER",2),struct.pack("=I",0x40|0x04|0x100))
            s.bind((name,));s.setblocking(False)
            self.socks[spi]=s;self.rx[s]=spi
    def check(self):
        if board()["state"]!=self.block:raise RuntimeError("operator changed latch during setup")
    def pump(self,seconds):
        end=time.monotonic()+seconds
        while time.monotonic()<end:
            for sock in select.select(list(self.rx),[],[],max(0,end-time.monotonic()))[0]:
                for _ in range(128):
                    try:raw,anc,flags,_=sock.recvmsg(16,socket.CMSG_SPACE(TS.size))
                    except BlockingIOError:break
                    addr,dlc,data=PACK.unpack(raw);spi=self.rx[sock]
                    if addr&0x20000000:raise RuntimeError("CAN controller error "+spi)
                    if addr>>29!=4 or dlc!=8 or flags&(socket.MSG_TRUNC|socket.MSG_CTRUNC):continue
                    stamp=None
                    for lev,k,v in anc:
                        if lev==socket.SOL_SOCKET and k==SO_NS:
                            sec,nsec=TS.unpack(v);age=(time.time_ns()-sec*10**9-nsec)/1e9
                            if 0<=age<=2:stamp=time.monotonic()-age
                    if stamp is None:continue
                    kind=addr>>24&31;src=addr>>8&255;dst=addr&255
                    self.kinds[kind]+=1
                    if dst in IDS[spi] and kind in (1,3,4,5,6,7,18,22,23,24,25,26):
                        # Own sends are not looped back to this socket. Do not compete with another writer.
                        if kind!=4 or src!=HOST or data!=bytes(8):
                            raise RuntimeError(f"external command type={kind} {spi}/{dst}")
                        self.last_cmd[spi,dst]=stamp;self.explicit_stops[spi,dst]+=1
                    axis=(spi,src)
                    if axis not in AXES:continue
                    if kind==17 and dst==HOST and data[:4]==struct.pack("<HH",KEY,0) and (addr>>16&255)==0:
                        self.replies[axis]=(stamp,struct.unpack_from("<I",data,4)[0])
                    if kind==21 and any(data):raise RuntimeError(f"drive fault/warning {axis}: {data.hex()}")
                    if kind not in (2,24) or (kind==2 and data.startswith(b"\x00\xc4V")):continue
                    self.addresses[kind,dst]+=1
                    if dst not in (HOST,255):raise RuntimeError(f"reports destined to other master: {axis} dst={dst} kind={kind}")
                    mode=addr>>22&3;fault=addr>>16&63
                    self.latest[axis]=(stamp,mode,fault)
                    if mode or fault:raise RuntimeError(f"{axis} not fault-free RESET (mode={mode}, fault={fault})")
                    # Separate periodic reports from responses to STOP, parameter write or reporting switch.
                    if kind==24 or stamp-self.last_cmd.get(axis,0)>.030:
                        self.feedback[axis].append(stamp)
    def send(self,a,op):
        permitted={"inspect":(),"report":("report",),"watchdog":("read","watchdog"),"verify":("read",)}
        if op not in permitted[self.stage]:raise ValueError("stage does not permit this frame")
        if op in ("report","watchdog"):self.last_cmd[a]=time.monotonic()
        if self.socks[a[0]].send(frame(a,op))!=16:raise RuntimeError("short CAN send")
        self.tx[op]+=1
    def good(self,a):
        now=time.monotonic()
        return (len(self.feedback[a])>=4 and now-self.feedback[a][-1]<.10 and now-self.feedback[a][-4]<.30
                and a in self.latest and self.latest[a][1:]==(0,0))
    def read(self,a):
        for _ in range(3):
            after=time.monotonic();self.send(a,"read");self.pump(.032)
            if a in self.replies and self.replies[a][0]>after:return self.replies[a][1]
        raise RuntimeError("no fresh watchdog readback "+str(a))
    def result(self,period):
        now=time.monotonic()
        rows=[]
        for a in AXES:
            seq=[t for t in self.feedback[a] if t>=period]
            gaps=[(y-x)*1000 for x,y in zip([period]+seq,seq+[now])]
            stat=self.latest.get(a);v=self.replies.get(a)
            rows.append(dict(spi=a[0],id=a[1],periodic=len(seq),max_gap_ms=round(max(gaps),1),status_age_ms=round((now-stat[0])*1000,1) if stat else None,
                             reset=bool(stat and stat[1:]==(0,0) and 0<=now-stat[0]<.1),timeout_ticks=v[1] if v else None))
        return dict(rows=rows,tx=dict(self.tx),wire_types=dict(self.kinds),
                    report_addresses={str(k):v for k,v in self.addresses.items()},existing_stop_commands=sum(self.explicit_stops.values()))

def run(c):
    c.pump(.65);stage=c.stage
    if stage=="report":
        for a in AXES:
            if c.good(a):continue
            c.check()
            for _ in range(2):
                c.send(a,"report");c.pump(.35)
                if c.good(a):break
            if not c.good(a):raise RuntimeError("no continuous Reset stream after reporting request "+str(a))
    if stage in ("verify","watchdog"):
        for a in AXES:
            if stage=="watchdog":
                c.check();c.pump(.035)
                if not all(map(c.good,AXES)):raise RuntimeError("12 fresh periodic Reset streams not confirmed")
            old=c.read(a)
            if stage=="watchdog" and old==0:
                if not all(map(c.good,AXES)):raise RuntimeError("status expired before watchdog write")
                c.send(a,"watchdog");c.pump(.065)
                if c.read(a)!=TICKS:raise RuntimeError("watchdog value did not read back "+str(a))
            elif stage=="watchdog" and not 100<=old<=TICKS:raise RuntimeError("unexpected existing watchdog; retained "+str((a,old)))
    t=time.monotonic();c.pump(10 if stage=="verify" else .6)
    info=c.result(t)
    if stage=="verify":
        info["watchdog_readback_pass"]=all(row["timeout_ticks"] is not None and 100<=row["timeout_ticks"]<=TICKS for row in info["rows"])
        info["continuous_reset_pass"]=all(row["periodic"]>=15 and row["reset"] and row["max_gap_ms"]<100 for row in info["rows"])
        samples=[]
        for _ in range(8):
            s=board();m=s["telemetry"]
            samples.append(dict(state=s["state"],active=s["active"],ready=s["ready"],commissioned=s["commissioned"],
                                stop_confirmed=s["disable_confirmed"],stop_pending=s["stop_pending"],can_reset=s["can_reset"],
                                q_online=m["joints_online"],ticks=m["drive_timeout_ticks"],enabled=m["enabled"],
                                faults=m["faults"],blockers=s["reasons"]))
            c.pump(.19)
        info["supervisor_samples"]=samples
        info["supervisor_checks_pass"]=all(
            r["ticks"]==[row["timeout_ticks"] for row in info["rows"]] and len(r["enabled"])==12 and
            all(e is False for e in r["enabled"]) and r["faults"]==[0]*12 and r["state"]==c.block and
            not any("未确认有效电机通信超时" in msg for msg in r["blockers"]) for r in samples)
    c.check();return info

def main():
    stage=sys.argv[1]
    if stage not in ("inspect","report","watchdog","verify"):raise ValueError("unknown stage")
    with ExitStack() as st:
        lock=st.enter_context(open("/run/lock/doso-rs02-setup.lock","a"));fcntl.flock(lock,fcntl.LOCK_EX|fcntl.LOCK_NB)
        c=Capture(st,stage)
        try:info=run(c)
        except Exception as exc:
            print(json.dumps(dict(stage=stage,error=str(exc),**c.result(c.start))),flush=True);raise
        print(json.dumps(dict(stage=stage,**info)),flush=True)
if __name__=="__main__":main()

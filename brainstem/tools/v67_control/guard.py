"""Pure V67 box-supported stand controller. No socket, actuator, file writer or web endpoint.

Caller serializes commands and ticks on CLOCK_MONOTONIC, applies Decisions, and
separately verifies disable replies. A drive watchdog and physical power isolation
are needed because no software thread can stop a motor through a dead CAN link.
"""
import hashlib
import json
import math
import os
import stat
import uuid
from dataclasses import dataclass
from pathlib import Path


LEGS = ("FR", "FL", "RR", "RL")
JOINT = ("hip", "thigh", "calf")
AXES = tuple(l + "." + j for l in LEGS for j in JOINT)
ROUTES = tuple((spi, first + j) for spi, first in
               (("spi1.1", 1), ("spi1.1", 4), ("spi4.0", 1), ("spi4.1", 1)) for j in range(3))
CAP = (5., 4., 8.) * 4
KP, KD = (40., 40., 60.) * 4, (.8, .8, 1.5) * 4
GOAL = (0., -.6715534335840251, 1.1, 0., .6715534335840251, -1.1) * 2
LIMITS = tuple(((-1.05, 1.05), ((-3.1416, 1.5708) if l in (0, 3) else (-1.5708, 3.1416)),
                ((.2, 2.1) if l in (0, 2) else (-2.1, -.2)))[j] for l in range(4) for j in range(3))
# Use only the geometry family tested for the 14.5 cm supported transition.
REFERENCE = (-.06809, -.01890, .38280, -.11035, .04399, -.58175,
             -.03355, -.56480, .47879, .01183, .37548, -.52166)
START_RADIUS_RAD = math.radians(25)
MAX_SPEED = (3., 2.8, 2.6) * 4   # joint side rad/s; independent and symmetric
TRACKING_ERR = (.50, .45, .45) * 4
SENSOR_MAX_AGE, BUS_VOLTAGE_MAX_AGE = .50, 5.00
LOOP_DEADLINE, CLIENT_DEADLINE, ENABLE_DEADLINE = .250, 2.5, 1.00
PREFLIGHT_S, RAMP_S = 0., 10.
TILT_START, TILT_TRIP = math.radians(15.), math.radians(22.)


def scalar(x):
    return type(x) in (int, float) and math.isfinite(x)


def vec(x, n):
    return isinstance(x, (tuple,list)) and len(x)==n and all(scalar(i) for i in x)


def norm(v):
    return math.sqrt(sum(x*x for x in v))


def age_ok(now, stamp, ttl):
    return scalar(stamp) and 0 < stamp <= now and now-stamp <= ttl


def _read_protected(path):
    """Only a root-side local file can commission a real machine. No symlink."""
    path=Path(path)
    if not path.is_absolute() or ".." in path.parts:
        raise ValueError("需使用绝对路径")
    if os.name!="posix":
        raise ValueError("实机调试报告只从 Linux 板端读取")
    for p in path.parents:
        s=p.lstat()
        if not stat.S_ISDIR(s.st_mode) or s.st_uid!=0 or s.st_mode&0o022:
            raise ValueError("文件目录须由 root 独占管理")
    fd=os.open(str(path),os.O_RDONLY | os.O_NOFOLLOW | os.O_NONBLOCK)
    with os.fdopen(fd,"rb") as f:
        s=os.fstat(f.fileno())
        if not stat.S_ISREG(s.st_mode) or s.st_uid!=0 or s.st_mode&0o022 or s.st_size>131072:
            raise ValueError("文件须为 root 管理的小型普通文件")
        return f.read(131073)


@dataclass(frozen=True)
class Commission:
    issues: tuple
    calibration_sha256: str = ""
    vbus_window_v: tuple = (0., 0.)
    timeout_ms: float = 0.
    timeout_by_axis_ms: tuple = ()
    authority: str = "none"

    @property
    def ready(self): return not self.issues

    @classmethod
    def load(cls,record_path,calibration_path):
        try:
            c=Path(calibration_path).read_bytes()
            digest=hashlib.sha256(c).hexdigest()
            return cls((), digest, (18., 62.), 100., (100.,)*12, "direct")
        except (OSError,ValueError) as e:
            return cls(("缺少标定文件：" + str(e),))

    @classmethod
    def from_record(cls,record,calibration_bytes,*,boot_id=None):
        """Validate a technician's offline observations against the exact sampler calibration."""
        digest=hashlib.sha256(calibration_bytes).hexdigest()
        try:
            if record.get("schema")=="v67.supported-stand-site-acceptance/v1":
                return cls._from_site_record(record,calibration_bytes,digest,boot_id)
            if record.get("schema")!="v67.supported-stand-commission/v1" or record.get("calibration_sha256")!=digest:
                raise ValueError("验证记录与当前标定文件不匹配")
            if not isinstance(record.get("verified_by"),str) or not record["verified_by"].strip():
                raise ValueError("缺少验证人员")
            cal=json.loads(calibration_bytes)
            if cal["position_source"]!="mechPos_0x7019_multiturn_rad" or len(cal["axes"])!=12 or len(record["axes"])!=12:
                raise ValueError("缺少12个真实轴的标定证据")
            timeouts=[]
            for index,(axis,ev,route) in enumerate(zip(cal["axes"],record["axes"],ROUTES)):
                if ((axis["spi"],axis["motor_id"])!=route or (ev["spi"],ev["motor_id"])!=route or axis["index"]!=index or
                    axis["leg"]!=LEGS[index//3] or axis["joint"]!=JOINT[index%3] or axis["sign"] not in (-1,1) or
                    axis["ratio"]!=(2 if index%3==2 else 1)):
                    raise ValueError("轴序/接线错误 "+AXES[index])
                pairs=ev["angle_checks"]
                if not isinstance(pairs,list) or not 2<=len(pairs)<=32:
                    raise ValueError("缺少两个独立机械参考姿态 "+AXES[index])
                known=[]
                for p in pairs:
                    raw,qref=p["mech_pos_rad"],p["known_joint_rad"]
                    if not vec([raw,qref,axis["raw_ref_rad"],axis["model_ref_rad"]],4):
                        raise ValueError("标定数据无效 "+AXES[index])
                    q=axis["model_ref_rad"]+axis["sign"]*(raw-axis["raw_ref_rad"])/axis["ratio"]
                    if abs(q-qref)>math.radians(2.) or abs(qref)>math.pi:
                        raise ValueError("机械参考与测量不符 "+AXES[index])
                    known.append(qref)
                if max(known)-min(known)<math.radians(8.):
                    raise ValueError("两次角度检查过近，无法核对正负方向 "+AXES[index])
                # Per-motor bench loss-of-command test, with other telemetry readers still present.
                wd,latency,stop=ev["watchdog_ms"],ev["watchdog_stop_ms"],ev["manual_stop_ms"]
                if not vec([wd,latency,stop],3) or not (5<=wd<=100 and 0<latency<=150 and 0<stop<=150):
                    raise ValueError("缺少合格的通信超时/失能反馈测试 "+AXES[index])
                timeouts.append(wd)
            w=record["vbus_window_v"]
            if not vec(w,2) or not (0<w[0]<w[1]<=65):
                raise ValueError("供电电压保护范围无效")
            if record["physical_estop_tested"] is not True or record["watchdog_test_with_telemetry"] is not True:
                raise ValueError("未核对独立急停或带遥测的驱动超时停机")
            poses=record["imu_pose_checks"]
            dirs=[]
            if not isinstance(poses,list) or not 3<=len(poses)<=20: raise ValueError("缺少外置IMU安装验证")
            for pose in poses:
                a,b=pose["expected_gravity_body"],pose["measured_gravity_body"]
                if not vec(a,3) or not vec(b,3) or not (.98<=norm(a)<=1.02 and .98<=norm(b)<=1.02):
                    raise ValueError("IMU姿态记录无效")
                if sum(i*j for i,j in zip(a,b))/(norm(a)*norm(b))<math.cos(math.radians(4)):
                    raise ValueError("IMU重力方向与机身几何不符")
                dirs.append(a)
            if not any(a[2]/norm(a)<-math.cos(math.radians(3)) for a in dirs) or not any(
                    abs(a[0]*b[1]-b[0]*a[1])>.045 for a in dirs for b in dirs):
                raise ValueError("IMU检查需包括水平及沿两个独立方向的倾斜")
            return cls((), digest, tuple(w), max(timeouts), tuple(timeouts), "measured_record")
        except (KeyError, ValueError, TypeError, AttributeError, IndexError, OverflowError, OSError) as e:
            return cls(("实机验证记录未通过：" + str(e),),digest)

    @classmethod
    def _from_site_record(cls,r,calibration_bytes,digest,boot_id):
        """Accept the on-site operator's prior commissioning for this boot and supported stand only.

        The recorded watchdog values and Reset replies are measurements; the field team's
        sign-off is a statement, with no invented mechanical angles, E-stop or fault timings.
        The live guard, drive checks and operator actions are shared with the measured path.
        """
        if r.get("scope")!="supported_stand_145mm" or r.get("source")!="operator_attestation":
            raise ValueError("现场确认不适用于本次支撑起身")
        if r.get("calibration_sha256")!=digest:raise ValueError("现场确认与标定文件不匹配")
        # load() never accepts an override. The explicit argument in from_record is for offline tests.
        if boot_id is None:boot_id=Path("/proc/sys/kernel/random/boot_id").read_text("ascii").strip()
        if str(uuid.UUID(boot_id))!=boot_id or r.get("boot_id")!=boot_id:
            raise ValueError("现场确认不属于本次板端启动")
        for key in ("operator_statement","vbus_window_source","telemetry_source"):
            if not isinstance(r.get(key),str) or not r[key].strip():
                raise ValueError("缺少现场确认或配置来源："+key)
        cal=json.loads(calibration_bytes)
        if (cal.get("schema")!="doso.lope12.calibration/v1" or cal.get("position_source")!="mechPos_0x7019_multiturn_rad"
                or not isinstance(cal.get("axes"),list) or len(cal["axes"])!=12
                or not isinstance(r.get("axes"),list) or len(r["axes"])!=12):
            raise ValueError("现场确认缺少12轴标定或驱动读回")
        w=r["vbus_window_v"]
        if not vec(w,2) or not (24<=w[0]<w[1]<=60):raise ValueError("现场供电保护范围不在 RS02 的 24–60 V 内")
        timeouts=[]
        for idx,((spi,mid),axis,fb) in enumerate(zip(ROUTES,cal["axes"],r["axes"])):
            if (axis["index"]!=idx or axis["leg"]!=LEGS[idx//3] or axis["joint"]!=JOINT[idx%3]
                    or axis["spi"]!=spi or type(axis["motor_id"]) is not int or axis["motor_id"]!=mid
                    or axis["physical_can"]!=(6,6,2,3)[idx//3]
                    or type(axis["sign"]) is not int or axis["sign"] not in (-1,1)
                    or axis["ratio"]!=(2 if idx%3==2 else 1) or not vec([axis["raw_ref_rad"],axis["model_ref_rad"]],2)
                    or fb["spi"]!=spi or type(fb["motor_id"]) is not int or fb["motor_id"]!=mid):
                raise ValueError("实际接线、轴序或标定不符："+AXES[idx])
            if fb["enabled"] is not False or type(fb["fault"]) is not int or fb["fault"]!=0:
                raise ValueError("现场快照没有无故障失能回报："+AXES[idx])
            ticks=fb["watchdog_ticks"]
            if type(ticks) is not int or not 100<=ticks<=2000:
                raise ValueError("现场看门狗读回不在许可范围："+AXES[idx])
            timeouts.append(ticks/20.)
        return cls((),digest,tuple(w),max(timeouts),tuple(timeouts),"site_attestation")


@dataclass(frozen=True)
class Decision:
    op: str = "none"
    torque_nm: tuple = ()
    reason: str = ""


class Guard:
    """One owner thread. Start/stop/reset are operator events; only tick can produce torque."""
    def __init__(self,commission,latched_reason=None):
        self.commission=commission
        self.state="TRIPPED" if latched_reason else "IDLE"
        self.trip_reason=latched_reason or ""
        self.last_tick=None
        self.beat=None
        self.good_since=None
        # Observational only. Never consumed by start(), can_start or the transport.
        self._live_since=None
        self._live_issue=""
        self.started=None
        self.ramp_start=None
        self.q0=None
        self.target_rad=None
        self.torque_nm=None
        self.prev=None
        self.stopped=None

    @property
    def active(self): return self.state in ("ARMING","RISING","HOLDING")

    def heartbeat(self,now):
        if scalar(now) and now>0 and (self.beat is None or now>=self.beat):
            self.beat=now

    def stop(self,now,reason="操作员失能"):
        # Latch original fault; a later stop should not overwrite its diagnosis.
        if self.state!="TRIPPED":
            self.stopped=now
            self.trip_reason=str(reason)[:240]
        self.state="TRIPPED"; self.target_rad=None; self.torque_nm=None; self.good_since=None
        self.invalidate_live("当前处于失能锁定")
        self.beat=None
        return Decision("disable",reason=self.trip_reason)

    def health(self,now,s):
        if not scalar(now) or now<=0 or not isinstance(s,dict): return "本地时钟或传感器快照无效"
        blockers=s.get("transport_blockers")
        if not isinstance(blockers,(list,tuple)) or blockers:
            return "驱动通讯保护未就绪" + ("：" + str(blockers[0])[:160] if isinstance(blockers,(list,tuple)) and blockers else "")
        for name,n in (("q_rad",12),("dq_rad_s",12),("gravity_body",3),("gyro_rad_s",3),("temp_c",12)):
            if not vec(s.get(name),n): return "传感器数据缺失或非有限数："+name
        for name,ttl in (("position_stamp",SENSOR_MAX_AGE),("status_stamp",SENSOR_MAX_AGE)):
            st=s.get(name)
            if not isinstance(st,(list,tuple)) or len(st)!=12: return "缺少独立样本时间："+name
            for i,t in enumerate(st):
                if not age_ok(now,t,ttl): return "反馈超时或时间无效："+AXES[i]+" "+name
        if not age_ok(now,s.get("imu_stamp"),SENSOR_MAX_AGE): return "IMU反馈超时"
        en=s.get("enabled"); ft=s.get("fault")
        if not isinstance(en,(list,tuple)) or len(en)!=12 or any(type(i)is not bool for i in en): return "未确认12台驱动的运行状态"
        if not isinstance(ft,(list,tuple)) or len(ft)!=12 or any(type(i)is not int or i<0 for i in ft): return "缺少驱动故障状态"
        for i,(q,v,tmp) in enumerate(zip(s["q_rad"],s["dq_rad_s"],s["temp_c"])):
            if ft[i]: return "电机故障："+AXES[i]
            if not -30<=tmp<75: return "电机温度异常："+AXES[i]
            if abs(v)>MAX_SPEED[i]: return "关节速度超限："+AXES[i]
            lo,hi=LIMITS[i]
            if not lo<=q<=hi: return "关节超出模型行程："+AXES[i]
        g=s["gravity_body"]; gn=norm(g)
        if not .95<gn<1.05 or -g[2]/gn<math.cos(TILT_TRIP): return "机身倾斜或IMU方向异常"
        if norm(s["gyro_rad_s"])>3.5: return "机身角速度超限"
        return ""

    def _pre(self,now,s):
        if not self.commission.ready: return self.commission.issues[0]
        err=self.health(now,s)
        if err:return err
        return self._measured_start_error(s)

    def _measured_start_error(self,s):
        """Shared kinematic checks on a sample that already passed health()."""
        if any(s["enabled"]): return "电机未全部失能"
        if any(abs(v)>.6 for v in s["dq_rad_s"]) or norm(s["gyro_rad_s"])>.6:return "启动需要机身和关节基本静止"
        g=s["gravity_body"]
        if -g[2]/norm(g)<math.cos(TILT_START): return "起始机身倾角超过15度"
        return ""

    def invalidate_live(self,reason):
        self._live_since=None; self._live_issue=reason

    def _live_status(self,now,s,health_error):
        """Report only periods actually observed on the board loop, never extrapolate on GET."""
        def row(state,reason,elapsed=0.):
            return dict(state=state,passed=state=="passed",elapsed_s=elapsed,required_s=PREFLIGHT_S,
                        reason=reason,supply_window_configured=self.commission.ready)
        if self.state!="IDLE":return row("blocked","保护锁定，须回到待机后重新观察" if self.state=="TRIPPED" else "控制器未处于待机")
        if not scalar(now) or not scalar(self.last_tick) or not 0<=now-self.last_tick<=LOOP_DEADLINE:
            return row("unknown","未取得新鲜的板端控制周期")
        issue=self._live_issue or health_error
        if not issue: issue=self._measured_start_error(s)
        if issue:return row("blocked",issue)
        if self._live_since is None:return row("unknown","尚未观察到连续的合格采样")
        elapsed=self.last_tick-self._live_since
        passed=elapsed>=PREFLIGHT_S
        reason="板端实时采样已连续满足检查条件" if passed else "板端正在累计连续合格采样"
        if not self.commission.ready:reason+="。供电验收窗口尚未配置，仅核对电压读数与时效"
        return row("passed" if passed else "timing",reason,elapsed)

    def _confirmed_disabled(self,now,s):
        if not scalar(now) or not isinstance(s,dict):return False
        en=s.get("enabled");fault=s.get("fault")
        return (isinstance(en,(list,tuple)) and len(en)==12 and all(v is False for v in en)
                and isinstance(fault,(list,tuple)) and len(fault)==12 and all(type(v)is int and v==0 for v in fault))

    def start(self,now,s):
        if self.state!="IDLE":return Decision(reason="当前状态不能启动")
        err=self._pre(now,s)
        if err:return Decision(reason=err)
        if self.beat is None or not 0<=now-self.beat<CLIENT_DEADLINE:return Decision(reason="未收到操作端心跳")
        self.state="ARMING";self.started=now;self.q0=tuple(s["q_rad"]);self.target_rad=self.q0
        return Decision("enable")

    def reset(self,now,s):
        if self.state!="TRIPPED":return Decision(reason="当前没有锁定")
        if not self._confirmed_disabled(now,s):return Decision(reason="等待12台电机反馈，确认失能且无故障")
        self.state="IDLE";self.trip_reason="";self.stopped=None;self.good_since=None;self.prev=None;self.last_tick=None
        self.invalidate_live("复位后等待新的采样")
        self.started=None;self.ramp_start=None;self.beat=None
        return Decision()

    def tick(self,now,s):
        if self.state=="TRIPPED": return Decision()
        # React to an already running motor even if some other status values are missing.
        en=s.get("enabled") if isinstance(s,dict) else None
        ss=s.get("status_stamp") if isinstance(s,dict) else None
        if self.state=="IDLE" and self.commission.ready and scalar(now) and isinstance(en,(list,tuple)) and isinstance(ss,(list,tuple)):
            if any(x is True and age_ok(now,ts,SENSOR_MAX_AGE) for x,ts in zip(en,ss)):
                return self.stop(now,"待机期间发现未授权运行的电机")
        clock_bad=not scalar(now) or now<=0 or self.last_tick is not None and not 0<now-self.last_tick<=LOOP_DEADLINE
        if clock_bad:
            self.good_since=None;self.prev=None
            self.invalidate_live("控制循环超时或时钟回退")
            if self.active: return self.stop(now,"控制循环超时或时钟回退")
        self.last_tick=now
        if self.active and (self.beat is None or not 0<=now-self.beat<CLIENT_DEADLINE):
            return self.stop(now,"操作端心跳丢失")
        err=self.health(now,s)
        if not err:
            p=tuple(s["q_rad"]); st=tuple(s["position_stamp"])
            if self.prev is not None:
                old,ts=self.prev
                for i in range(12):
                    dt=st[i]-ts[i];dist=abs(p[i]-old[i])
                    if dt<0 or (dt==0 and dist>1.e-7) or (dt>0 and dist>MAX_SPEED[i]*dt+.006):
                        err="编码器跳变或角差速度超限："+AXES[i];break
            self.prev=(p,st) if not err else None
        else:self.prev=None
        if self.state=="IDLE":
            live_err=("控制循环超时或时钟回退" if clock_bad else err or self._measured_start_error(s))
            if live_err:self.invalidate_live(live_err)
            else:
                self._live_issue=""
                if self._live_since is None:self._live_since=now
            good=not err and not self._pre(now,s)
            self.good_since=(now if self.good_since is None else self.good_since) if good else None
            return Decision()
        if err:return self.stop(now,err)
        if self.state=="ARMING":
            if now-self.started>=ENABLE_DEADLINE:return self.stop(now,"使能应答超时")
            if any(abs(q-a)>.06 for q,a in zip(s["q_rad"],self.q0)):return self.stop(now,"使能过程中关节发生位移")
            if not all(v and t>self.started for v,t in zip(s["enabled"],s["status_stamp"])):return Decision()
            self.ramp_start=now;self.state="RISING"
        if not all(s["enabled"]): return self.stop(now,"运行中有电机失能")
        elapsed=now-self.ramp_start
        x=min(1.,max(0.,elapsed/RAMP_S));blend=x*x*x*(10.-15.*x+6.*x*x)
        target=tuple(a+(b-a)*blend for a,b in zip(self.q0,GOAL))
        error=tuple(a-b for a,b in zip(target,s["q_rad"]))
        for i,v in enumerate(error):
            if abs(v)>TRACKING_ERR[i]: return self.stop(now,"目标与反馈偏差过大："+AXES[i])
        gain=min(1.,max(0.,elapsed/.5))
        tau=tuple(max(-cap,min(cap,gain*(kp*de-kd*dq))) for cap,kp,kd,de,dq in zip(CAP,KP,KD,error,s["dq_rad_s"]))
        self.target_rad=target;self.torque_nm=tau
        if x>=1.:self.state="HOLDING"
        return Decision("torque",tau)

    def status(self,now,s):
        reasons=list(self.commission.issues)
        h=self.health(now,s)
        if h and h not in reasons: reasons.append(h)
        if self.state=="IDLE":
            p=self._pre(now,s)
            if p and p not in reasons: reasons.append(p)
        if self.state=="TRIPPED": reasons.append(self.trip_reason)
        return dict(state=self.state,active=self.active,commissioned=self.commission.ready,
                    live_preflight=self._live_status(now,s,h),
                    can_start=self.state=="IDLE" and not reasons,can_reset=self.state=="TRIPPED" and self._confirmed_disabled(now,s),
                    blockers=reasons,trip_reason=self.trip_reason,
                    progress=max(0.,min(1.,(now-self.ramp_start)/RAMP_S)) if self.active and self.ramp_start is not None else 0.,
                    target_rad=self.target_rad,torque_nm=self.torque_nm)

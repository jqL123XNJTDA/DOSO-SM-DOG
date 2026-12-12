"""Offline only. No CAN operations, serial operations or network calls."""
import copy
import csv
import hashlib
import json
import math
from pathlib import Path
import tempfile
import unittest

try:
    from .guard import AXES, CAP, GOAL, LIMITS, MAX_SPEED, REFERENCE, ROUTES, Commission, Guard
except ImportError:
    from guard import AXES, CAP, GOAL, LIMITS, MAX_SPEED, REFERENCE, ROUTES, Commission, Guard

BASE=Path(__file__).absolute().parents[2]
CFILE=BASE/"deploy/v67-calibration.json"


def good_q():
    q=list(REFERENCE);q[2]=.412
    return q


def sample(t,enabled=False,q=None):
    return dict(transport_blockers=[],q_rad=good_q() if q is None else list(q),dq_rad_s=[0.]*12,
                gravity_body=[0.,0.,-1.],gyro_rad_s=[0.]*3,joint_stamp=[t]*12, position_stamp=[t]*12,
                status_stamp=[t]*12,vbus_stamp=[t]*12,imu_stamp=t,enabled=[enabled]*12,fault=[0]*12,
                temp_c=[22.]*12,vbus_v=[47.]*12)


def record():
    # Deliberately synthetic evidence used only in unit tests; never a field report.
    b=CFILE.read_bytes()
    a=json.loads(b)["axes"]
    g=[(0,0,-1),(0.3,0,-math.sqrt(.91)),(0,-0.3,-math.sqrt(.91))]
    return dict(schema="v67.supported-stand-commission/v1",verified_by="unit test",calibration_sha256=hashlib.sha256(b).hexdigest(),
                vbus_window_v=[36.,56.],watchdog_test_with_telemetry=True,physical_estop_tested=True,
                axes=[dict(spi=axis["spi"],motor_id=axis["motor_id"],manual_stop_ms=20,watchdog_ms=50,watchdog_stop_ms=60,
                           angle_checks=[dict(known_joint_rad=q,mech_pos_rad=axis["raw_ref_rad"]+(q-axis["model_ref_rad"])*axis["sign"]*axis["ratio"]) for q in (.65,.85)]) for axis in a],
                imu_pose_checks=[dict(expected_gravity_body=list(z),measured_gravity_body=list(z)) for z in g])


def warm(comm=None):
    if comm is None: comm=Commission.from_record(record(),CFILE.read_bytes())
    g=Guard(comm)
    for k in range(125):
        t=1+k*.005
        g.tick(t,sample(t))
    g.heartbeat(t)
    return g,t


def arm():
    g,t=warm()
    assert g.start(t,sample(t)).op=="enable"
    t+=.005
    assert g.tick(t,sample(t,True)).op=="torque"
    return g,t


class TestStand(unittest.TestCase):
    def test_operator_acceptance_is_scoped_and_does_not_arm(self):
        # Synthetic operator and board fixtures, never a field report.
        b=CFILE.read_bytes();boot="a2234567-1234-4020-8000-123456789012"
        s=dict(schema="v67.supported-stand-site-acceptance/v1",scope="supported_stand_145mm",
               source="operator_attestation",operator_statement="test fixture: protected stand accepted",
               calibration_sha256=hashlib.sha256(b).hexdigest(),boot_id=boot,
               vbus_window_v=[45.,50.],vbus_window_source="fixture 48V supported test",
               telemetry_source="12 synthetic healthy Reset replies",
               axes=[dict(spi=spi,motor_id=mid,watchdog_ticks=2000,enabled=False,fault=0) for spi,mid in ROUTES])
        def parse(r):return Commission.from_record(r,b,boot_id=boot)
        c=parse(s);self.assertTrue(c.ready,c.issues);self.assertEqual(c.authority,"site_attestation")
        self.assertEqual(Commission.from_record(record(),b).authority,"measured_record")
        self.assertEqual(c.timeout_by_axis_ms,(100.,)*12);self.assertEqual(c.vbus_window_v,(45.,50.))
        for edit in (lambda r:r.pop("operator_statement"),lambda r:r.update(boot_id="00000000-0000-4000-8000-000000000000"),
                lambda r:r.update(scope="walking"),lambda r:r.update(source="simulation"),lambda r:r.update(calibration_sha256="0"*64),
                lambda r:r["axes"].pop(),lambda r:r["axes"][0].update(motor_id=True),lambda r:r["axes"][10].update(spi="spi1.0"),
                lambda r:r["axes"][4].update(fault=3),lambda r:r["axes"][3].update(enabled=True),
                lambda r:r["axes"][2].update(watchdog_ticks=0),lambda r:r["axes"][7].update(watchdog_ticks=2001),
                lambda r:r.pop("telemetry_source"),lambda r:r.update(vbus_window_source=""),lambda r:r.update(vbus_window_v=[12,61])):
            bad=copy.deepcopy(s);edit(bad);self.assertFalse(parse(bad).ready,bad)
        g=Guard(c);t=4.;g.tick(t,sample(t));self.assertEqual(g.start(t,sample(t)).op,"none")
        g,t=warm(c);self.assertEqual(g.state,"IDLE");self.assertTrue(g.status(t,sample(t))["can_start"])
        outside=sample(t);outside["q_rad"][0]+=.36
        self.assertEqual(g.start(t,outside).op,"none")
        g,t=warm(c);low=sample(t);low["vbus_v"][7]=44.;self.assertEqual(g.start(t,low).op,"none")
        g,t=warm(c);self.assertEqual(g.start(t,sample(t)).op,"enable")
        t+=.005;fast=sample(t,True);fast["dq_rad_s"][4]=20.
        self.assertEqual(g.tick(t,fast).op,"disable")

    def test_live_window_measured_at_ticks_separate_from_commission(self):
        g=Guard(Commission(("无实机记录",)))
        self.assertEqual(g.status(1.,{})["live_preflight"]["state"],"unknown")
        for k in range(100):
            t=1.+k*.005
            self.assertEqual(g.tick(t,sample(t)).op,"none")
        # HTTP GET alone does not extend the time observed by the loop.
        live=g.status(1.501,sample(t))["live_preflight"]
        self.assertEqual(live["state"],"timing");self.assertAlmostEqual(live["elapsed_s"],.495)
        t=1.5;g.tick(t,sample(t));st=g.status(t,sample(t));live=st["live_preflight"]
        self.assertTrue(live["passed"]);self.assertEqual(live["elapsed_s"],.5)
        self.assertFalse(live["supply_window_configured"]);self.assertIn("电压",live["reason"])
        self.assertFalse(st["commissioned"]);self.assertFalse(st["can_start"]);self.assertIsNone(g.good_since)
        g.heartbeat(t);self.assertEqual(g.start(t,sample(t)).op,"none")
        self.assertFalse(g.status(t+.051,sample(t))["live_preflight"]["passed"])
        for bad_time in (t+.2,t-.1):
            g.tick(bad_time,sample(bad_time))
            self.assertEqual(g.status(bad_time,sample(bad_time))["live_preflight"]["state"],"blocked")
        t=1.405;g.tick(t,sample(t))
        self.assertEqual(g.status(t,sample(t))["live_preflight"]["state"],"timing")

    def test_live_window_resets_on_bad_samples_stop_or_reset(self):
        for target,value in (("dq_rad_s",[.4]+[0.]*11),("q_rad",[.3]+good_q()[1:]),
                             ("gyro_rad_s",[0.,.36,0.]),("fault",[1]+[0]*11),
                             ("enabled",[True]+[False]*11),("vbus_stamp",[.01]*12),
                             ("temp_c",[75.]+[24.]*11),("status_stamp",[.01]*12),
                             ("transport_blockers",["BUS-OFF"])):
            with self.subTest(target=target):
                g,t=warm(Commission(("无实机记录",)));self.assertTrue(g.status(t,sample(t))["live_preflight"]["passed"])
                t+=.005;s=sample(t);s[target]=value;g.tick(t,s)
                self.assertEqual(g.status(t,s)["live_preflight"]["state"],"blocked")
                t+=.005;g.tick(t,sample(t));self.assertFalse(g.status(t,sample(t))["live_preflight"]["passed"])
        g,t=warm();g.stop(t,"人工失能");self.assertEqual(g.status(t,sample(t))["live_preflight"]["state"],"blocked")
        t+=.01;g.reset(t,sample(t));self.assertFalse(g.status(t,sample(t))["live_preflight"]["passed"])

    def test_observation_distinguishes_stable_pose_from_encoder_jump(self):
        g=Guard(Commission(("未验收",)));q=good_q();q[0]+=.17
        for k in range(130):
            t=1.+k*.005
            g.tick(t,sample(t,q=q))
        self.assertIn("起始范围",g.status(t,sample(t,q=q))["live_preflight"]["reason"])
        g,t=warm(Commission(("未验收",)));q=good_q();q[3]+=.04;t+=.005
        g.tick(t,sample(t,q=q));st=g.status(t,sample(t,q=q))
        self.assertIn("编码器跳变",st["live_preflight"]["reason"])
        self.assertFalse(st["live_preflight"]["passed"])

    def test_goals_ranges_match_physical_slot_contract(self):
        base=BASE.parent/"smalldog_v67/config/model_contract.json"
        j=json.loads(base.read_bytes())
        for k,n in enumerate(j['joint_order']):
            self.assertEqual(GOAL[k],j['standing_joint_angles_rad'][n])
            self.assertEqual(LIMITS[k],tuple(j['joint_position_limits_rad'][n]))

    def test_evidence_fails_closed(self):
        b=CFILE.read_bytes()
        r=record()
        self.assertTrue(Commission.from_record(r,b).ready)
        for mut in (lambda x:x.update(calibration_sha256="0"*64),
                    lambda x:x["axes"][0].update(watchdog_stop_ms=300),
                    lambda x:x["axes"][3].update(spi="spi1.0"),
                    lambda x:x["axes"][0]["angle_checks"][1].update(mech_pos_rad=-1.),
                    lambda x:x.update(physical_estop_tested=False),
                    lambda x:x.update(watchdog_test_with_telemetry=False),
                    lambda x:x.update(imu_pose_checks=[x["imu_pose_checks"][0]]*3)):
            bad=copy.deepcopy(r);mut(bad)
            self.assertFalse(Commission.from_record(bad,b).ready)
        with tempfile.TemporaryDirectory() as td:
            self.assertFalse(Commission.load(Path(td)/"missing",CFILE).ready)
        g,t=warm(Commission(("待验证",)))
        self.assertEqual(g.start(t,sample(t)).op,"none")

    def test_start_requires_stability_and_owner_heartbeat(self):
        g,t=warm()
        g.beat=None
        self.assertEqual(g.start(t,sample(t)).op,"none")
        g.heartbeat(t)
        position=sample(t)
        position['q_rad'][2]=.3828
        self.assertEqual(g.start(t,position).op,"none")
        g.good_since=t
        self.assertEqual(g.start(t,sample(t)).op,"none")

    def test_preexisting_running_motor_is_stopped(self):
        g=Guard(Commission(("待验证",)))
        self.assertEqual(g.tick(8,{}).op,"none")
        s=dict(enabled=[None]*11+[True],status_stamp=[None]*11+[7.99])
        self.assertEqual(g.tick(8.01,s).op,"none")  # passive commissioning observer
        g=Guard(Commission.from_record(record(),CFILE.read_bytes()))
        self.assertEqual(g.tick(8.01,s).op,"disable")

    def test_all_ack_and_zero_first_command_then_bounded_10sec(self):
        g,t=warm(); self.assertEqual(g.start(t,sample(t)).op,"enable")
        self.assertEqual(g.start(t,sample(t)).op,"none")
        t+=.005;part=sample(t,True);part['enabled'][11]=False
        self.assertEqual(g.tick(t,part).op,"none")
        t+=.005;stale=sample(t,True);stale['status_stamp'][0]=g.started
        self.assertEqual(g.tick(t,stale).op,"none")
        t+=.005;self.assertEqual(g.tick(t,sample(t,True)).torque_nm,(0.,)*12)
        t0=t;q=good_q();max_mag=0.
        for i in range(1,2010):
            t=t0+i*.005
            if i%35==0:g.heartbeat(t)
            # Synthetic instrumented plant follows the last ideal reference (no physical I/O).
            d=g.tick(t,sample(t,True,q))
            self.assertEqual(d.op,"torque")
            self.assertTrue(all(abs(a)<=b for a,b in zip(d.torque_nm,CAP)))
            max_mag=max(max_mag,max(map(abs,d.torque_nm)))
            if i<2000:self.assertEqual(g.state,"RISING")
            q=g.target_rad
        self.assertGreater(max_mag,0)
        self.assertEqual(g.state,"HOLDING")
        for a,b in zip(q,GOAL):self.assertAlmostEqual(a,b)

    def test_every_runaway_axis_trips_and_holds_latch(self):
        for i in range(12):
            g,t=arm();t+=.005;s=sample(t,True)
            s["dq_rad_s"][i]=(-1 if i%2 else 1)*(MAX_SPEED[i]+.01)
            d=g.tick(t,s)
            self.assertEqual(d.op,"disable")
            self.assertIn(AXES[i],d.reason)
            self.assertEqual(g.state,"TRIPPED")
            g.heartbeat(t+.1)
            self.assertEqual(g.start(t+.1,sample(t+.1)).op,"none")
            self.assertEqual(g.tick(t+.2,sample(t+.2)).op,"none")

    def test_sensor_time_and_protection_faults(self):
        for mutation in (
                lambda s:s.update(imu_stamp=s["imu_stamp"]-.105),
                lambda s:s.update(gyro_rad_s=[float("inf"),0,0]),
                lambda s:s.update(gravity_body=[.5,0,-.866]),
                lambda s:s.update(transport_blockers=["bus-off"]),
                lambda s:s["q_rad"].__setitem__(1,s["q_rad"][1]+.12),
                lambda s:s['joint_stamp'].__setitem__(4,s["imu_stamp"]-.12),
                lambda s:s["status_stamp"].__setitem__(9,s["imu_stamp"]+.01),
                lambda s:s["q_rad"].__setitem__(4,float("nan")),
                lambda s:s["enabled"].__setitem__(5,None),
                lambda s:s["enabled"].__setitem__(8,False),
                lambda s:s["vbus_v"].__setitem__(2,3.),
                lambda s:s["temp_c"].__setitem__(3,78.),
                lambda s:s["fault"].__setitem__(2,1)):
            g,t=arm();t+=.005;s=sample(t,True);mutation(s)
            self.assertEqual(g.tick(t,s).op,"disable")
        g,t=arm()
        self.assertEqual(g.tick(t+.055,sample(t+.055,True)).op,"disable")
        g,t=arm();g.beat=t-1.
        self.assertEqual(g.tick(t+.005,sample(t+.005,True)).op,"disable")
        g,t=arm();self.assertEqual(g.tick(t-.01,sample(t-.01,True)).op,"disable")

    def test_manual_stop_clears_lease_requires_new_disabled_acks(self):
        g,t=arm();self.assertEqual(g.stop(t+.005).op,"disable")
        self.assertEqual(g.stop(t+.006).op,"disable")
        self.assertNotEqual(g.reset(t+.01,sample(t,False)).reason,"")
        self.assertNotEqual(g.reset(t+.011,sample(t+.011,True)).reason,"")
        self.assertEqual(g.reset(t+.02,sample(t+.02,False)).reason,"")
        self.assertIsNone(g.beat)
        self.assertEqual(g.state,"IDLE")
        self.assertEqual(g.start(t+.02,sample(t+.02,False)).op,"none")

    def test_partial_enable_timeout_and_tracking_failure(self):
        g,t=warm();g.start(t,sample(t));t0=t
        for i in range(1,85):
            t=t0+.005*i; d=g.tick(t,sample(t,False))
            if d.op=="disable":break
        self.assertEqual(g.state,"TRIPPED"); self.assertIn("使能应答",g.trip_reason)
        g,t=arm()
        # Encoder and speed stay valid, but the joint does not follow its requested target.
        for i in range(1,2200):
            now=t+.005*i
            if i%20==0:g.heartbeat(now)
            if g.tick(now,sample(now,True)).op=="disable":break
        self.assertIn("偏差",g.trip_reason)

    def test_replay_archived_145mm_10s_simulation(self):
        # Replay geometry, posture and 50 Hz angle changes from the original successful
        # near-measurement MuJoCo trial. Status/voltage are expressly test doubles.
        report=BASE.parent/"simulation/supported/20261209-box145-variants/boundary_sensitivity-nominal_10s.csv"
        with report.open() as f: rows=list(csv.DictReader(f))
        order=json.loads((BASE.parent/"smalldog_v67/config/model_contract.json").read_bytes())['joint_order']
        q0=[float(rows[0][n]) for n in order]; prev=q0
        g=Guard(Commission.from_record(record(),CFILE.read_bytes()))
        for k in range(120):
            t=1+k*.005
            g.tick(t,sample(t,q=q0))
        g.heartbeat(t);self.assertEqual(g.start(t,sample(t,q=q0)).op,"enable")
        # One guard observation per archive frame; interval 20 ms is inside its 50 ms deadline.
        t0=t
        for k,row in enumerate(rows):
            t=t0+float(row['time_s'])
            q=[float(row[n]) for n in order]
            s=sample(t,True,q)
            s['dq_rad_s']=[(b-a)/.02 for a,b in zip(prev,q)]
            w,x,y,z=[float(row[n]) for n in ('qw','qx','qy','qz')]
            s['gravity_body']=[2*(w*y-x*z),-2*(w*x+y*z),-1+2*(x*x+y*y)]
            if k%10==0:g.heartbeat(t)
            d=g.tick(t,s)
            self.assertEqual(d.op,"torque",f"t={row['time_s']}: {d.reason}")
            self.assertTrue(all(abs(v)<=cap for v,cap in zip(d.torque_nm,CAP)))
            prev=q
        self.assertEqual(g.state,"HOLDING")


if __name__=="__main__": unittest.main()

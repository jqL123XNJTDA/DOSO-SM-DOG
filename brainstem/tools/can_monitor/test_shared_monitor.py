"""Real cache file, publisher thread and legacy API adapters, with no hardware sockets."""
import io
import json
import math
from pathlib import Path
import sys
import tempfile
import time
import unittest
from types import SimpleNamespace
from unittest.mock import Mock, patch

HERE=Path(__file__).absolute().parent
sys.path.insert(0,str(HERE.parent))
from v67_control.monitor_cache import LAYOUT, Publisher, Reader, pack
from server import Handler, PORTS, configure_collectors


class FakeImu:
    stats={"device":"/dev/serial/by-id/test-hi91"}
    def __init__(self,t):self.t=t
    def latest(self):return self.t,[0.,math.pi/2,0.],[0.,0.,-1.]
    def latest_attitude(self):return self.t,[.5,.5,.5,.5],[0.,0.,1.]


def frame(t):
    return dict(sample_stamp=t,bus_names={"spi1.1":"can5","spi4.0":"can1","spi4.1":"can2"},
                vbus_v=[45.+i*.1 for i in range(12)],vbus_stamp=[t-.05]*12,
                raw_mech_rad=[10+i for i in range(12)],raw_position_stamp=[t-.02]*12,
                q_rad=[0]*12,transport_blockers=[])


class Interop(unittest.TestCase):
    def setUp(self):
        self.tmp=tempfile.TemporaryDirectory();self.addCleanup(self.tmp.cleanup)
        self.root=Path(self.tmp.name);self.file=self.root/"monitor.json"
        self.marker=self.root/"calibration.json";self.marker.touch();self.server=SimpleNamespace()

    def get(self,path):
        h=Mock(path=path,wfile=io.BytesIO());h.server=self.server
        Handler.do_GET(h);h.send_response.assert_called_once_with(200)
        return json.loads(h.wfile.getvalue())

    def start_reader(self):
        with patch("server.Monitor",side_effect=AssertionError("legacy active CAN reader")), \
             patch("server.Imu",side_effect=AssertionError("legacy IMU reader")), \
             patch("server.Calibration",side_effect=AssertionError("legacy CAN listener")), \
             patch("server.threading.Thread",side_effect=AssertionError("unexpected hardware thread")):
            self.assertEqual(configure_collectors(self.server,marker=self.marker,cache=self.file),"v67_control")

    def test_end_to_end(self):
        self.start_reader()
        t=time.monotonic();self.server.monitor.clock=lambda:t+.15
        pub=Publisher(self.file)
        try:
            pub.publish(frame(t),FakeImu(t))
            for i in range(100):
                if self.file.exists():break
                time.sleep(.01)
            self.assertTrue(self.file.exists())
        finally:pub.close()
        status=self.get("/api/status");pose=self.get("/api/pose")
        self.assertEqual(status,pose)
        self.assertTrue(status["fresh"]);self.assertEqual(len(status["buses"]),4)
        self.assertEqual([b["leg"] for b in status["buses"]],["FL","FR","RR","RL"])
        self.assertEqual([(b["port"],[m["id"] for m in b["motors"]]) for b in status["buses"]],
                         [("CAN 6",[4,5,6]),("CAN 6",[1,2,3]),("CAN 2",[1,2,3]),("CAN 3",[1,2,3])])
        for b in status["buses"]:
            for m in b["motors"]:
                i=LAYOUT.index((b["spi"],m["id"]))
                self.assertEqual((m["motor_rad"],m["voltage"],m["status"]),(10+i,round(45+i*.1,2),"online"))
        cal=self.get("/api/calibration")
        self.assertTrue(all(r["raw_rad"]==10+LAYOUT.index((r["spi"],r["id"])) and r["frame_seq"]==int((t-.02)*1e6) for r in cal["joints"]))
        imu=self.get("/api/imu")
        self.assertEqual(imu["sample"]["gyro_dps"],[0.,90.,0.]);self.assertEqual(imu["sample"]["quat_wxyz"],[.5]*4)
        self.assertEqual(imu["sample"]["accel_g"],[0.,0.,1.]);self.assertIsNone(imu["hz"])
        self.assertLessEqual(abs(imu["age_ms"]-150),1)
        self.server.monitor.clock=lambda:t+1.1
        self.assertFalse(self.get("/api/status")["fresh"])
        self.assertIsNone(self.get("/api/imu")["sample"])
        self.assertTrue(all(r["raw_rad"] is None for r in self.get("/api/calibration")["joints"]))
        self.file.write_text("{");self.assertEqual(self.get("/api/status")["buses"][0]["state"],"WAIT")
        self.file.unlink();self.marker.unlink()
        self.assertIsNone(self.get("/api/imu")["sample"])  # No hardware fallback if marker disappears.

    def test_individual_stale_corrupt_and_no_synthetic_frames(self):
        self.start_reader();t=500.;self.server.monitor.clock=lambda:t+.2;f=frame(t)
        f["raw_position_stamp"][0]-=3;f["vbus_stamp"][0]-=4
        f["transport_blockers"]=["spi4.1: CAN offline"]
        f["raw_position_stamp"][1]=t+1
        packet=pack(f,FakeImu(t));self.file.write_text(json.dumps(packet))
        cal=self.get("/api/calibration")["joints"]
        self.assertIsNone(next(r["raw_rad"] for r in cal if r["leg"]=="FR" and r["id"]==1))
        self.assertIsNone(next(r["raw_rad"] for r in cal if r["leg"]=="FR" and r["id"]==2))
        self.assertTrue(all(r["state"]=="unavailable" for r in cal if r["leg"]=="RL"))
        fr=self.get("/api/status")["buses"][1];self.assertEqual(fr["motors"][0]["status"],"offline")
        self.assertIsNone(fr["motors"][0]["voltage"])
        before=self.get("/api/calibration")["joints"][0]["frame_seq"]
        f["sample_stamp"]+=.05
        self.file.write_text(json.dumps(pack(f,FakeImu(t))))
        self.assertEqual(self.get("/api/calibration")["joints"][0]["frame_seq"],before)
        self.assertEqual(self.get("/api/imu")["frame_ts"],t)
        for field in ["stamp","q","gyro"]:
            p=pack(f,FakeImu(t));p["imu"][field]=None
            self.file.write_text(json.dumps(p));self.assertIsNone(self.get("/api/imu")["sample"])
        p=pack(f,FakeImu(t));p["stamp"]=t+50;self.file.write_text(json.dumps(p))
        self.assertFalse(self.get("/api/status")["fresh"])
        p["stamp"]=t;p["raw_mech_rad"]=[10];self.file.write_text(json.dumps(p))
        self.assertFalse(self.get("/api/status")["fresh"])
        p=pack(f,FakeImu(t));p["vbus_v"][2]=10**400;self.file.write_text(json.dumps(p))
        self.assertIsNone(self.get("/api/status")["buses"][1]["motors"][2]["voltage"])

    def test_explicit_mode_without_marker(self):
        self.marker.unlink()
        with patch("server.Monitor",side_effect=AssertionError):
            self.assertEqual(configure_collectors(self.server,True,self.marker,self.file),"v67_control")
        self.assertFalse(self.get("/api/status")["fresh"])

if __name__=="__main__":unittest.main()

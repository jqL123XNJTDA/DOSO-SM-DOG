import struct
import unittest
from pathlib import Path
from lope12_calibration import load_calibration
from v67_shadow_capture import ACTIVE, FRAME, HOST, POS, VEL, decode, observation, read_request


class TestAcquisition(unittest.TestCase):
    def test_every_request_is_exactly_two_register_reads(self):
        for bus, ids in ACTIVE.items():
            for i in ids:
                for key in (POS,VEL):
                    addr, length, data = FRAME.unpack(read_request(bus,i,key))
                    self.assertEqual((addr,length,data),(0x91000000|HOST<<8|i,8,struct.pack("<H6x",key)))
                    reply = FRAME.pack(0x91000000|i<<8|HOST,8,struct.pack("<HHf",key,0,-2.0))
                    self.assertEqual(decode(bus,reply),(i,key,-2.0))
        for args in [("spi1.0",1,POS),("spi1.1",7,POS),("spi4.1",4,POS),("spi1.1",1,0x7005)]:
            with self.assertRaises((KeyError,ValueError)):
                read_request(*args)
        for address in [0x910001ff,0x810001fd,0x910006fd,0xd10001fd]:
            self.assertIsNone(decode("spi4.0",FRAME.pack(address,8,struct.pack("<HHf",POS,0,1))))

    def test_complete_samples_and_stale_velocity(self):
        cal=load_calibration(Path(__file__).absolute().parents[1]/"deploy"/"v67-calibration.json")
        src={}
        for a in cal.joints:
            src[a.spi,a.motor_id,POS]=(99.99,a.raw_ref_rad)
            src[a.spi,a.motor_id,VEL]=(99.98,0.123)
        imu=(99.998,[0.,0.,0.],[0.,0.,-1.])
        good=observation(cal,src,imu,100.)
        self.assertEqual(good["q_rad"],[a.model_ref_rad for a in cal.joints])
        self.assertEqual(good["dq_rad_s"],[a.velocity(0.123) for a in cal.joints])
        src["spi1.1",4,VEL]=(98.,0.123)
        missing=observation(cal,src,None,100.)
        self.assertEqual(set(missing),{"t_us","skip"})
        self.assertIn("FL.hip vel",missing["skip"]); self.assertIn("IMU",missing["skip"])

if __name__=="__main__": unittest.main()

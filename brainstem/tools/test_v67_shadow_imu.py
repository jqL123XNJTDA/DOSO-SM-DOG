"""Pure unit and PTY tests, no board or network access."""
import binascii
import errno
import math
import os
from pathlib import Path
import pty
import select
import struct
import termios
import threading
import time
import unittest
from unittest.mock import patch

import v67_shadow_imu as m


def frame(tick):
    payload = bytearray(76)
    payload[0] = 0x91
    struct.pack_into("<I", payload, 8, tick)
    struct.pack_into("<3f", payload, 24, 10., 20., -30.)
    struct.pack_into("<4f", payload, 60, 1., 0., 0., 0.)
    head = b"\x5a\xa5"+struct.pack("<H",len(payload))
    return head+struct.pack("<H", binascii.crc_hqx(head + payload, 0))+payload


class ImuTest(unittest.TestCase):
    def test_shared_age_identity_and_units(self):
        row = dict(online=True, port="/dev/ttyUSB0", gyro_rad_s=[0.,2.,3.],
                   last_seen=1000.07, quat=[math.sqrt(.5), math.sqrt(.5),0.,0.])
        stamp, (seen, gyro, g) = m._shared(row, Path("/dev/ttyUSB0"),1000.1,400.1)
        self.assertAlmostEqual(seen, 400.07)
        self.assertEqual(gyro, (0.,2.,3.))
        self.assertAlmostEqual(g[1], -1.)
        with self.assertRaises(ValueError):
            m._shared(row,Path("/dev/ttyUSB1"),1000.1,400.1)
        with self.assertRaises(ValueError):
            m._shared(row,Path("/dev/ttyUSB0"),1001.,400.1)

    def test_split_and_bad_crc(self):
        stats = dict(crc_errors=0,invalid_frames=0)
        good = frame(712)
        bad = bytearray(good)
        bad[5] ^= 0xad
        buf = bytearray(b"test"+bad+good[:11])
        self.assertEqual(list(m._frames(buf,stats)), [])
        buf.extend(good[11:])
        one, = m._frames(buf,stats)
        self.assertEqual(stats["crc_errors"], 1)
        self.assertEqual(one[0], 712)
        self.assertAlmostEqual(one[1][2], math.radians(-30))
        self.assertEqual(one[2], (0.,0.,-1.))

    def test_answering_service_never_opens_serial(self):
        with patch.object(m,"_device",return_value=Path("/dev/null")), \
             patch.object(m,"_state",return_value={"online":False}), \
             patch.object(m,"_claim",side_effect=AssertionError("opened serial")), \
             m.ImuInput() as imu:
            self.assertEqual(imu.source,"board_telemetry")
            self.assertIsNone(imu.latest())

    def test_direct_pty_no_writes_and_clock_progression(self):
        master, slave = pty.openpty()
        path = os.ttyname(slave)
        try:
            if os.geteuid() == 0:
                with self.assertRaisesRegex(OSError,"busy"):
                    m._claim(Path(path))
            os.close(slave)
            slave = None
            with patch.object(m, "DEVICE", path), \
                 patch.object(m, "_device", return_value=Path(path)), \
                 patch.object(m, "_state", side_effect=ConnectionRefusedError()), \
                 patch.object(m,"_other_owners",return_value=[]), \
                 patch.object(os,"geteuid",return_value=0), \
                 m.ImuInput() as imu:
                self.assertEqual(imu.source, "exclusive_readonly_hi91", imu.stats)
                for n in range(4):
                    os.write(master, frame(1000+10*n))
                    time.sleep(.012)
                sample = imu.latest()
                self.assertIsNotNone(sample, imu.stats)
                self.assertEqual(sample[2], (0.,0.,-1.))
                # Duplicate device timestamps must not renew the sample age.
                for _ in range(22):
                    os.write(master, frame(1030))
                    time.sleep(.011)
                self.assertIsNone(imu.latest())
                self.assertGreater(imu.stats["repeats"],2)
                # PTY master would see echo or any payload transmitted by reader.
                self.assertFalse(select.select([master],[],[],0)[0])
        finally:
            if slave is not None:
                os.close(slave)
            os.close(master)

    def test_slow_ownership_scan_does_not_starve_reader_and_conflict_blocks_output(self):
        master, slave = pty.openpty()
        path = os.ttyname(slave)
        os.close(slave)
        scanning, let_scan_finish = threading.Event(), threading.Event()
        def owners(dev, fd=None):
            if threading.current_thread() is threading.main_thread():
                return []  # initial pre/post checks
            scanning.set()
            let_scan_finish.wait(.6)
            return [(71,8)]  # simulate root bypass of TIOCEXCL
        try:
            with patch.object(m,"DEVICE",path), patch.object(m,"_device",return_value=Path(path)), \
                 patch.object(m,"_state",side_effect=ConnectionRefusedError()), \
                 patch.object(m,"_other_owners",side_effect=owners), \
                 patch.object(m,"OWNER_CHECK_S",.02), patch.object(os,"geteuid",return_value=0), \
                 m.ImuInput() as imu:
                self.assertTrue(scanning.wait(.25),imu.stats)
                for n in range(24):
                    os.write(master, frame(5000+n*10))
                    time.sleep(.01)
                v = imu.latest()
                self.assertIsNotNone(v,imu.stats)
                self.assertLess(time.monotonic()-v[0], .040)
                self.assertGreater(imu.stats["samples"], 12)
                let_scan_finish.set()
                self.assertTrue(imu._owner_lost.wait(.2))
                self.assertIsNone(imu.latest())
                self.assertIn("ownership changed",imu.stats["last_error"])
        finally:
            let_scan_finish.set()
            os.close(master)

    def test_timed_out_owner_verification_blocks_even_fresh_serial_input(self):
        m0 = m.ImuInput()
        m0.source = "exclusive_readonly_hi91"
        m0._value = (time.monotonic(),(0,0,0),(0,0,-1))
        m0._owner_deadline = time.monotonic() - .001
        self.assertIsNone(m0.latest())


if __name__ == "__main__":
    unittest.main()

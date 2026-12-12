import math
import unittest
from contextlib import ExitStack
from unittest.mock import patch

import imu


def row(**kwargs):
    data = dict(online=True, port='/dev/ttyUSB0', hz=99.8, last_seen=2000.0,
                quat=[math.sqrt(.5), 0., 0., math.sqrt(.5)],
                acc_g=[0, 0, 1], gyro_rad_s=[0, math.pi/2, -math.pi])
    data.update(kwargs)
    return data


class ImuTests(unittest.TestCase):
    def setUp(self):
        stack = ExitStack()
        self.addCleanup(stack.close)
        # Resolve the by-id symlink but never open a tty.
        self.exists = stack.enter_context(patch('imu.os.path.exists', return_value=True))
        stack.enter_context(patch('imu.os.path.realpath',
                                  side_effect=lambda p: '/dev/ttyUSB0' if p == imu.DEVICE else p))
        self.wall = stack.enter_context(patch('imu.time.time', return_value=2000.05))
        self.mono = stack.enter_context(patch('imu.time.monotonic', return_value=100.05))
        self.fetch = stack.enter_context(patch('imu.read_state', return_value=row()))
        self.m = imu.Imu()

    def state(self):
        self.m.refresh()
        return self.m.snapshot()

    def test_metrics_and_normalized_quaternion(self):
        self.fetch.return_value = row(quat=[1.02*math.sqrt(.5), 0., 0., 1.02*math.sqrt(.5)],
                                      euler_deg=[-3,2,0])
        v = self.state()
        self.assertEqual(v['state'], 'online')
        self.assertEqual((v['frame_ts'],v['hz'],v['source'],v['age_ms']),
                         (2000., 99.8, 'board_telemetry', 50))
        self.assertEqual(v['sample']['gyro_dps'], [0, 90, -180])
        self.assertEqual(v['sample']['accel_g'], [0, 0, 1])
        for a,e in zip(v['sample']['rpy_deg'], (0,0,90)): self.assertAlmostEqual(a,e)
        self.assertAlmostEqual(math.hypot(*v['sample']['quat_wxyz']), 1.)

    def test_old_future_zero_or_nan_timestamp(self):
        for ts, state in ((1999.,'no_data'),(2000.2,'invalid'),(0,'invalid'),(float('nan'),'invalid')):
            with self.subTest(ts=ts):
                self.fetch.return_value = row(last_seen=ts)
                v = self.state()
                self.assertEqual(v['state'], state)
                self.assertIsNone(v['sample'])

    def test_repeat_then_new_sample(self):
        self.state()
        # Even a bad local wall clock returning constant age must not renew.
        self.mono.return_value = 101.1
        v = self.state()
        self.assertEqual(v['state'], 'no_data')
        self.assertIsNone(v['sample'])
        self.fetch.return_value = row(last_seen=2001.08)
        self.wall.return_value = 2001.10
        v = self.state()
        self.assertEqual((v['state'],v['age_ms']), ('online',20))

    def test_cache_expiry_without_backend_refresh(self):
        self.state()
        self.mono.return_value = 101.1
        v = self.m.snapshot()
        self.assertEqual(v['state'], 'no_data')
        self.assertIsNone(v['hz'])
        self.fetch.assert_called_once()

    def test_failed_fetch_wrong_imu_and_stop(self):
        self.state()
        self.fetch.side_effect = TimeoutError()
        v = self.state()
        self.assertEqual((v['state'],v['sample']), ('source_error',None))
        self.fetch.side_effect = None
        for patchdata, state in ((dict(port='/dev/ttyS5'),'wrong_device'),(dict(online=False),'no_data'),
                                 (dict(quat=[0,0,0,0]),'invalid'),(dict(acc_g=[0,float('nan'),0]),'invalid'),
                                 (dict(gyro_rad_s=[0,0]),'invalid'),(dict(hz=float('inf')),'invalid')):
            with self.subTest(patchdata=patchdata):
                self.fetch.return_value = row(**patchdata)
                v = self.state()
                self.assertEqual((v['state'],v['sample']), (state,None))
        self.exists.return_value = False
        self.assertEqual(self.state()['state'], 'missing')

    def test_snapshot_only_reads_cache(self):
        self.assertEqual(self.m.snapshot()['state'], 'waiting')
        self.fetch.assert_not_called()


class HttpTests(unittest.TestCase):
    @patch('imu.http.client.HTTPConnection')
    def test_get_only_local_state(self, ctor):
        conn=ctor.return_value
        conn.getresponse.return_value.status=200
        conn.getresponse.return_value.read.return_value=b'{"imu":{"online":true}}'
        self.assertEqual(imu.read_state(), {'online':True})
        ctor.assert_called_once_with("127.0.0.1",8766,timeout=.45)
        conn.request.assert_called_once_with('GET','/api/state')
        conn.close.assert_called_once()

    @patch('imu.http.client.HTTPConnection')
    def test_refuse_redirect(self, ctor):
        conn=ctor.return_value
        conn.getresponse.return_value.status=302
        with self.assertRaises(OSError): imu.read_state()
        self.assertEqual(conn.request.call_count, 1)
        conn.close.assert_called_once()

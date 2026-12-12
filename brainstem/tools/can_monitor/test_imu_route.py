import io
import json
import unittest
from unittest.mock import Mock

from server import Handler


class ImuRouteTests(unittest.TestCase):
    def test_calibration_observes_only_and_does_not_wake_other_samplers(self):
        handler = Mock(path="/api/calibration", wfile=io.BytesIO())
        snapshot = {"joints": [], "ttl_ms": 1000}
        handler.server.calibration.snapshot.return_value = snapshot
        Handler.do_GET(handler)
        handler.server.calibration.snapshot.assert_called_once_with()
        handler.server.monitor.snapshot.assert_not_called()
        handler.server.monitor.imu.snapshot.assert_not_called()
        handler.send_response.assert_called_once_with(200)
        self.assertEqual(json.loads(handler.wfile.getvalue()), snapshot)

    def test_imu_get_does_not_wake_motor_sampler(self):
        handler = Mock(path="/api/imu", wfile=io.BytesIO())
        sample = {"state": "waiting", "sample": None}
        handler.server.monitor.imu.snapshot.return_value = sample
        Handler.do_GET(handler)
        handler.server.monitor.imu.snapshot.assert_called_once_with()
        handler.server.monitor.snapshot.assert_not_called()
        handler.send_response.assert_called_once_with(200)
        self.assertEqual(json.loads(handler.wfile.getvalue()), sample)


if __name__ == "__main__":
    unittest.main()

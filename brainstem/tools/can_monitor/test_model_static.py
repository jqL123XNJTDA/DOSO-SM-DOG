import io
import unittest
from unittest.mock import Mock

from model_static import FILES, ROOT, serve_model
from pc_view import Viewer
from server import Handler


class ModelStaticTests(unittest.TestCase):
    def test_live_pose_page_is_passive_and_matches_sources(self):
        from build_live_pose import build
        bundle = build()
        self.assertEqual(bundle, (ROOT.parent / "pose.html").read_bytes())
        for cls in (Handler, Viewer):
            for path in ("/pose", "/pose/", "/calibration-model/live.html"):
                h = Mock(path=path, wfile=io.BytesIO())
                cls.do_GET(h)
                h.send_response.assert_called_once_with(200)
                self.assertEqual(bundle, h.wfile.getvalue())
                h.server.monitor.snapshot.assert_not_called()
                h.server.calibration.snapshot.assert_not_called()

    def test_model_page_does_not_read_hardware(self):
        for cls in (Handler, Viewer):
            h = Mock(path="/calibration-model/?leg=FR", wfile=io.BytesIO())
            cls.do_GET(h)
            h.send_response.assert_called_once_with(200)
            h.server.monitor.snapshot.assert_not_called()
            h.server.calibration.snapshot.assert_not_called()
            self.assertIn('整机'.encode(), h.wfile.getvalue())

    def test_asset_allowlist(self):
        for url, (filename, mime) in FILES.items():
            with self.subTest(url=url):
                h = Mock(wfile=io.BytesIO())
                self.assertTrue(serve_model(h, "/calibration-model/" + url))
                h.send_response.assert_called_once_with(200)
                h.send_header.assert_any_call("Content-Type", mime)
                self.assertEqual(h.wfile.getvalue(), (ROOT / filename).read_bytes())
        for suffix in ("../server.py", "%2e%2e/imu.py", "build_assets.py", "api/calibration"):
            h = Mock()
            self.assertTrue(serve_model(h, "/calibration-model/" + suffix))
            h.send_error.assert_called_once_with(404)
        self.assertFalse(serve_model(Mock(), "/api/status"))

    def test_model_url_without_slash_redirects(self):
        h = Mock()
        self.assertTrue(serve_model(h, "/calibration-model"))
        h.send_response.assert_called_once_with(308)
        h.send_header.assert_any_call("Location", "/calibration-model/")


if __name__ == "__main__":
    unittest.main()

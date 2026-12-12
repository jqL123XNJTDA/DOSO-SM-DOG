"""Local viewer for the RK3588 monitor. It has no access to CAN devices."""
import http.client
from pathlib import Path
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from model_static import serve_model


class Viewer(BaseHTTPRequestHandler):
    def do_GET(self):
        path = self.path.partition("?")[0]
        if serve_model(self, path):
            return
        if path in ("/", "/pose", "/pose/"):
            page = Path(__file__).with_name("index.html" if path == "/" else "pose.html")
            if not page.is_file():
                return self.send_error(404)
            body = page.read_bytes()
            code, mime = 200, "text/html; charset=utf-8"
        elif path in ("/api/status", "/api/imu", "/api/calibration", "/api/pose"):
            conn = http.client.HTTPConnection("192.168.1.131", 8092, timeout=1.3)
            try:
                conn.request("GET", path)
                response = conn.getresponse()
                body = response.read(65537)
                code = 200 if response.status == 200 and len(body) <= 65536 else 502
            except (OSError, http.client.HTTPException):
                body, code = b'{"error":"RK3588 unreachable"}', 503
            finally:
                conn.close()
            mime = "application/json"
        else:
            return self.send_error(404)
        self.send_response(code)
        self.send_header("Content-Type", mime)
        self.send_header("Content-Length", str(len(body)))
        self.send_header("Cache-Control", "no-store")
        self.end_headers()
        try:
            self.wfile.write(body)
        except ConnectionError:
            pass

    def log_message(self, fmt, *args):
        pass


if __name__ == "__main__":
    ThreadingHTTPServer(("127.0.0.1", 18092), Viewer).serve_forever()

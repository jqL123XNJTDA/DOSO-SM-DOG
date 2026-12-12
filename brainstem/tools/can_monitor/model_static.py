"""Serve the V67 calibration reference without calling any telemetry services."""
from pathlib import Path

PREFIX = "/calibration-model"
FILES = {
    "": ("index.html", "text/html; charset=utf-8"),
    "index.html": ("index.html", "text/html; charset=utf-8"),
    "viewer.js": ("viewer.js", "application/javascript; charset=utf-8"),
    "viewer.css": ("viewer.css", "text/css; charset=utf-8"),
    "model.json": ("model.json", "application/json"),
    "model.bin": ("model.bin", "application/octet-stream"),
    "reference.webp": ("reference.webp", "image/webp"),
}
ROOT = Path(__file__).absolute().with_name("calibration_model")


def serve_model(handler, path):
    if path in ("/pose", "/pose/", PREFIX + "/live.html"):
        # Use the same packaged UI on a board with only the passive angle reader
        # and on the PC mirror. This branch never asks the motor sampler for data.
        return send_file(handler, ROOT.parent / "pose.html", "text/html; charset=utf-8")
    if path == PREFIX:
        handler.send_response(308)
        handler.send_header("Location", PREFIX + "/")
        handler.send_header("Content-Length", "0")
        handler.end_headers()
        return True
    if not path.startswith(PREFIX + "/"):
        return False
    entry = FILES.get(path[len(PREFIX) + 1:])
    if entry is None:
        handler.send_error(404)
        return True
    return send_file(handler, ROOT / entry[0], entry[1])


def send_file(handler, file, mime):
    try:
        data = file.read_bytes()
    except FileNotFoundError:
        handler.send_error(404)
        return True
    handler.send_response(200)
    handler.send_header("Content-Type", mime)
    handler.send_header("Content-Length", str(len(data)))
    handler.send_header("Cache-Control", "no-cache")
    handler.send_header("X-Content-Type-Options", "nosniff")
    handler.end_headers()
    try:
        handler.wfile.write(data)
    except (ConnectionError, TimeoutError):
        pass
    return True

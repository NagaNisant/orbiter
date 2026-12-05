#!/usr/bin/env python3
"""A software stand-in for the IP Webcam app, for testing without a phone.

Serves the IP Webcam endpoints the Orbiter server uses
(`server/orbiter_server/camera_io.py`, `camera_stream.py`, `phone_sensor.py`):

  GET /photo.jpg, /photoaf.jpg   a generated JPEG still (frame counter + time)
  GET /video                     MJPEG, multipart/x-mixed-replace
  GET /focus, /nofocus           200, no-op
  GET /enabletorch, /disabletorch 200, no-op
  POST /settings/focus_distance  200, no-op
  GET /sensors.json              an EMPTY sensor buffer (no IMU data is made
                                 up, so the server shows the phone tilt as
                                 offline rather than a fake angle)
  GET /status                    404 — so the server treats it as IP Webcam,
                                 not as a CameraStreamer capture node

It is a test double, not a camera: the images are synthetic and carry no
geometry. Use it to exercise the camera URL setting, the live preview, manual
shots, scan-session storage and the Library without hardware.

    python tools/fake_ipwebcam.py --port 8080
    # then in the web UI: Machine config → Camera URL = http://127.0.0.1:8080

Options: --width/--height (default 1280x720), --fps (default 5),
--fail-photos to answer 503 on stills (to test the error path).
Needs Pillow (already a server dependency).
"""

from __future__ import annotations

import argparse
import io
import json
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

from PIL import Image, ImageDraw

_counter = 0
_lock = threading.Lock()


def make_jpeg(width: int, height: int, label: str) -> bytes:
    """A grey gradient frame with a label — recognisably synthetic."""
    global _counter
    with _lock:
        _counter += 1
        n = _counter
    img = Image.new("RGB", (width, height), (40, 44, 52))
    draw = ImageDraw.Draw(img)
    for x in range(0, width, 40):
        draw.line([(x, 0), (x, height)], fill=(60, 66, 78))
    for y in range(0, height, 40):
        draw.line([(0, y), (width, y)], fill=(60, 66, 78))
    draw.text((20, 20), f"FAKE IP WEBCAM  {label}  #{n}  {time.strftime('%H:%M:%S')}",
              fill=(230, 230, 230))
    buf = io.BytesIO()
    img.save(buf, "JPEG", quality=80)
    return buf.getvalue()


class Handler(BaseHTTPRequestHandler):
    server_version = "FakeIPWebcam/1.0"
    opts: argparse.Namespace

    def log_message(self, fmt: str, *args) -> None:  # quieter than the default
        if not self.opts.quiet:
            super().log_message(fmt, *args)

    def _send(self, code: int, body: bytes, ctype: str) -> None:
        self.send_response(code)
        self.send_header("Content-Type", ctype)
        self.send_header("Content-Length", str(len(body)))
        self.end_headers()
        self.wfile.write(body)

    def do_POST(self) -> None:  # noqa: N802
        if self.path.startswith("/settings/"):
            self._send(200, b"Ok", "text/plain")
        else:
            self._send(404, b"Not found", "text/plain")

    def do_GET(self) -> None:  # noqa: N802
        path = self.path.split("?", 1)[0]
        o = self.opts
        if path in ("/photo.jpg", "/photoaf.jpg", "/shot.jpg"):
            if o.fail_photos:
                self._send(503, b"camera busy", "text/plain")
                return
            self._send(200, make_jpeg(o.width, o.height, "still"), "image/jpeg")
        elif path == "/video":
            self._stream()
        elif path in ("/focus", "/nofocus", "/enabletorch", "/disabletorch"):
            self._send(200, b"Ok", "text/plain")
        elif path == "/sensors.json":
            self._send(200, json.dumps({}).encode(), "application/json")
        else:
            self._send(404, b"Not found", "text/plain")

    def _stream(self) -> None:
        boundary = "Ba4oTvQMY8ew04N8dcnM"
        self.send_response(200)
        self.send_header("Content-Type", f"multipart/x-mixed-replace;boundary={boundary}")
        self.end_headers()
        period = 1.0 / max(self.opts.fps, 0.1)
        try:
            while True:
                frame = make_jpeg(self.opts.width // 2, self.opts.height // 2, "video")
                self.wfile.write(
                    f"--{boundary}\r\nContent-Type: image/jpeg\r\n"
                    f"Content-Length: {len(frame)}\r\n\r\n".encode() + frame + b"\r\n")
                self.wfile.flush()
                time.sleep(period)
        except (BrokenPipeError, ConnectionResetError):
            pass


def main() -> None:
    ap = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    ap.add_argument("--host", default="127.0.0.1")
    ap.add_argument("--port", type=int, default=8080)
    ap.add_argument("--width", type=int, default=1280)
    ap.add_argument("--height", type=int, default=720)
    ap.add_argument("--fps", type=float, default=5.0)
    ap.add_argument("--fail-photos", action="store_true",
                    help="answer 503 on stills, to test the error path")
    ap.add_argument("--quiet", action="store_true")
    opts = ap.parse_args()
    Handler.opts = opts
    srv = ThreadingHTTPServer((opts.host, opts.port), Handler)
    print(f"fake IP Webcam on http://{opts.host}:{opts.port}  (Ctrl-C to stop)")
    try:
        srv.serve_forever()
    except KeyboardInterrupt:
        pass


if __name__ == "__main__":
    main()

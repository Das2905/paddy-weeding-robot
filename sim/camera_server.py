"""Stands in for the robot's camera board (an ESP32-CAM on the real robot): serves the simulated camera over HTTP.

  GET /capture.jpg   latest frame; header X-Capture-Us = capture time (simulated, same clock as the firmware)
  GET /stream        MJPEG stream
Both send CORS headers so the phone app (served by the firmware on another port) can read the pixels.
  python sim/camera_server.py [--port 8081] [--topic weeder/camera] [--quality 80]
"""
import argparse, threading, time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
import cv2
import numpy as np
from gz.transport13 import Node
from gz.msgs10.image_pb2 import Image


class Latest:
    def __init__(self, quality):
        self.cv = threading.Condition(); self.jpg = None; self.stamp_us = 0; self.seq = 0; self.q = quality

    def on_image(self, msg):
        img = np.frombuffer(msg.data, np.uint8).reshape(msg.height, msg.width, 3)
        ok, jpg = cv2.imencode(".jpg", cv2.cvtColor(img, cv2.COLOR_RGB2BGR), [cv2.IMWRITE_JPEG_QUALITY, self.q])
        if not ok:
            return
        st = msg.header.stamp
        with self.cv:
            self.jpg = jpg.tobytes(); self.stamp_us = st.sec * 1_000_000 + st.nsec // 1000; self.seq += 1
            self.cv.notify_all()


def make_handler(latest):
    class H(BaseHTTPRequestHandler):
        def log_message(self, *a):
            pass

        def _cors(self):
            self.send_header("Access-Control-Allow-Origin", "*")
            self.send_header("Access-Control-Expose-Headers", "X-Capture-Us")
            self.send_header("Cross-Origin-Resource-Policy", "cross-origin")

        def do_GET(self):
            if self.path.startswith("/capture"):
                with latest.cv:
                    if latest.jpg is None:
                        latest.cv.wait(5.0)
                    jpg, st = latest.jpg, latest.stamp_us
                if jpg is None:
                    self.send_response(503); self._cors(); self.end_headers(); return
                self.send_response(200); self._cors()
                self.send_header("Content-Type", "image/jpeg"); self.send_header("Content-Length", str(len(jpg)))
                self.send_header("X-Capture-Us", str(st)); self.send_header("Cache-Control", "no-store"); self.end_headers()
                self.wfile.write(jpg)
            elif self.path.startswith("/stream"):
                self.send_response(200); self._cors()
                self.send_header("Content-Type", "multipart/x-mixed-replace; boundary=frame"); self.end_headers()
                seq = -1
                try:
                    while True:
                        with latest.cv:
                            latest.cv.wait_for(lambda: latest.seq != seq, timeout=5.0)
                            jpg, seq = latest.jpg, latest.seq
                        if jpg is None:
                            continue
                        self.wfile.write(b"--frame\r\nContent-Type: image/jpeg\r\nContent-Length: " + str(len(jpg)).encode() + b"\r\n\r\n" + jpg + b"\r\n")
                except (BrokenPipeError, ConnectionResetError):
                    pass
            else:
                self.send_response(404); self._cors(); self.end_headers()
    return H


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--port", type=int, default=8081)
    ap.add_argument("--topic", default="weeder/camera")
    ap.add_argument("--quality", type=int, default=80)
    a = ap.parse_args()
    latest = Latest(a.quality)
    node = Node(); node.subscribe(Image, a.topic, latest.on_image)
    srv = ThreadingHTTPServer(("0.0.0.0", a.port), make_handler(latest)); srv.daemon_threads = True
    print(f"[camera_server] http://localhost:{a.port}/capture.jpg  /stream  (topic {a.topic})", flush=True)
    try:
        srv.serve_forever()
    except KeyboardInterrupt:
        pass


if __name__ == "__main__":
    main()

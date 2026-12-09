"""Virtual phone: does what the phone app (app/) does, without a browser, for automated runs.

Loop: fetch the latest camera frame (+ capture time) from the camera board, run the weed detector, send the boxes to
the firmware ("det"), keep the link alive (ping). With --mode auto it starts the firmware's auto-row mode and stops
when the firmware reports the end of the row (or after --timeout s of simulated time).

  ./run.sh python task/phone.py --mode auto --length 8.2 [--detector yolo|oracle] [--fps 4]
"""
import argparse, io, json, os, sys, threading, time, urllib.request
import numpy as np
from PIL import Image
sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
from task.wsclient import WsClient
from task.detector import YoloDetector, OracleDetector


def fetch(url):
    with urllib.request.urlopen(url, timeout=5) as f:
        return np.asarray(Image.open(io.BytesIO(f.read())).convert("RGB")), int(f.headers.get("X-Capture-Us", "0"))


class Phone:
    def __init__(self, detector="yolo", fps=4.0, cam="http://127.0.0.1:8081", ws_port=8080, truth=None, state_fn=None,
                 model=None, record=None):
        self.ws = WsClient(port=ws_port); self.cam = cam; self.period = 1.0 / fps
        self.kind = detector
        self.det = OracleDetector(truth) if detector == "oracle" else YoloDetector(model) if model else YoloDetector()
        self.state_fn = state_fn; self.pose_hist = []; self.stop = False; self.frames = 0; self.lat = []
        self.record = record; self.last = None
        self.mute = None                                             # callable -> True while the phone 'loses' the link

    def _truth_pose(self, ts):
        """oracle only: true pose at the capture time from the simulator's state messages"""
        st = self.state_fn()
        for e in (st or {}).get("events") or []:
            if e.get("event") in ("uprooted", "collected", "dropped"):
                self.det.removed.add(e["weed"])                     # the truth no longer has it in the ground
        if st:
            self.pose_hist.append((st["t"], st["x"], st["y"], st["z"], st["yaw"])); self.pose_hist = self.pose_hist[-100:]
        h = np.array(self.pose_hist)
        if not len(h):
            return None
        i = np.argmin(np.abs(h[:, 0] - ts)); return dict(x=h[i, 1], y=h[i, 2], z=h[i, 3], yaw=h[i, 4])

    def run(self, until=None):
        next_t = time.time()
        while not self.stop:
            try:
                img, ts_us = fetch(self.cam + "/capture.jpg")
            except Exception:
                time.sleep(0.2); continue
            t0 = time.time()
            if self.kind == "oracle":
                pose = self._truth_pose(ts_us * 1e-6)
                boxes = self.det(pose) if pose else []
            else:
                boxes = self.det(img)
            self.lat.append(time.time() - t0); self.frames += 1
            self.last = (img, ts_us, boxes)
            if self.record is not None:
                self.record.append((ts_us, boxes))
            if self.mute and self.mute():
                time.sleep(self.period); continue
            self.ws.send({"t": "det", "ts": ts_us, "w": img.shape[1], "h": img.shape[0], "boxes": [[b[0], round(b[1], 3)] + [round(v, 1) for v in b[2:]] for b in boxes]})
            self.ws.send({"t": "ping", "id": self.frames})
            if until and until(self.ws.telemetry):
                break
            next_t += self.period
            time.sleep(max(0.0, next_t - time.time()))
            if time.time() - next_t > 1.0:
                next_t = time.time()


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--mode", default="auto", choices=["auto", "watch"])
    ap.add_argument("--length", type=float, default=8.2)
    ap.add_argument("--detector", default="yolo", choices=["yolo", "oracle"])
    ap.add_argument("--fps", type=float, default=4.0)
    a = ap.parse_args()
    ph = Phone(a.detector, a.fps)
    if a.mode == "auto":
        ph.ws.send({"t": "mode", "m": "auto", "length": a.length})
    ph.run(until=lambda tel: tel and tel["phase"] == "done")
    print(json.dumps(ph.ws.telemetry, indent=0)[:2000])


if __name__ == "__main__":
    main()

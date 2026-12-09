"""Headless snapshot of a world: adds observer cameras to a copy of the world, runs the server for a moment and saves
PNGs from those cameras and the robot camera.  python tools/snapshot.py worlds/paddy_view.sdf out/snap  [--cam x y z roll pitch yaw]..."""
import argparse, os, re, subprocess, sys, time, threading
import numpy as np
from PIL import Image
from gz.transport13 import Node
from gz.msgs10.image_pb2 import Image as GzImage

ap = argparse.ArgumentParser(); ap.add_argument("world"); ap.add_argument("out")
ap.add_argument("--cam", type=float, nargs=6, action="append")
ap.add_argument("--w", type=int, default=1280); ap.add_argument("--h", type=int, default=720)
ap.add_argument("--wait", type=float, default=25)
a = ap.parse_args()
cams = a.cam or [[-2.6, -1.8, 1.4, 0, 0.42, 0.62], [0.3, 0.0, 0.9, 0, 0.75, 0.0]]
os.makedirs(a.out, exist_ok=True)
txt = open(a.world).read()
obs = "".join(f"""<model name="obs{i}"><static>true</static><pose>{' '.join(map(str, c))}</pose><link name="l">
<sensor name="c" type="camera"><always_on>1</always_on><update_rate>2</update_rate><topic>snap/obs{i}</topic>
<camera><horizontal_fov>1.1</horizontal_fov><image><width>{a.w}</width><height>{a.h}</height></image><clip><near>0.05</near><far>200</far></clip></camera></sensor></link></model>""" for i, c in enumerate(cams))
tmp = os.path.join(os.path.dirname(os.path.abspath(a.world)), "_snap_tmp.sdf")
open(tmp, "w").write(txt.replace("</world>", obs + "</world>"))
got = {}
def cb_factory(k):
    def cb(msg):
        if k not in got:
            got[k] = np.frombuffer(msg.data, np.uint8).reshape(msg.height, msg.width, 3).copy()
    return cb
node = Node()
topics = {f"obs{i}": f"snap/obs{i}" for i in range(len(cams))}; topics["robot"] = "weeder/camera"
for k, t in topics.items():
    node.subscribe(GzImage, t, cb_factory(k))
p = subprocess.Popen(["gz", "sim", "-s", "-r", tmp], stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
t0 = time.time()
while time.time() - t0 < a.wait and len(got) < len(topics):
    time.sleep(0.5)
time.sleep(1.0)
p.terminate(); p.wait(10); os.remove(tmp)
for k, im in got.items():
    Image.fromarray(im).save(f"{a.out}/{k}.png")
print("saved", sorted(got), "missing", sorted(set(topics) - set(got)))

"""Record the demo video of one auto row in simulation: chase camera + the robot camera with the detector's boxes +
telemetry, written with ffmpeg (H.264). Sim camera 10 Hz -> 30 fps video = 3x speed.

  ./run.sh python tools/make_video.py --seed 104 --length 3 --out out/video/weeding_row.mp4 [--detector yolo|oracle]
"""
import argparse, json, math, os, subprocess, sys, threading, time
import numpy as np
import cv2
sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
from gz.transport13 import Node
from gz.msgs10.image_pb2 import Image as GzImage
from gz.msgs10.pose_pb2 import Pose
from gz.msgs10.boolean_pb2 import Boolean
from sim.launch import SimRun, ROOT
from task.phone import Phone
from task.detector import CLASSES

W, H, FPS = 1280, 720, 30
PW = 640; VW = W + PW                          # video: chase view + robot camera panel
COL = {0: (90, 200, 90), 1: (40, 170, 255), 2: (255, 120, 60), 3: (220, 80, 220)}     # BGR per class
CHASE = np.array([-0.9, -0.75, 1.6])           # camera offset from the robot (world frame, the robot drives +x): high,
LOOK = np.array([0.45, 0.0, -0.2])             # looking down (~50 deg) at the crop just ahead of the arm


def q_look(d):
    """quaternion (w, x, y, z) of a camera (x forward) looking along d"""
    yaw = math.atan2(d[1], d[0]); pitch = -math.atan2(d[2], math.hypot(d[0], d[1]))
    cy, sy, cp, sp = math.cos(yaw / 2), math.sin(yaw / 2), math.cos(pitch / 2), math.sin(pitch / 2)
    return cy * cp, -sy * sp, cy * sp, sy * cp


def text(img, s, org, scale=0.6, color=(255, 255, 255), th=1):
    x, y = org                     # outline: same stroke at small offsets (a thicker stroke shifts every glyph)
    for dx, dy in ((-1, -1), (1, -1), (-1, 1), (1, 1), (0, 2)):
        cv2.putText(img, s, (x + dx, y + dy), cv2.FONT_HERSHEY_SIMPLEX, scale, (0, 0, 0), th, cv2.LINE_AA)
    cv2.putText(img, s, org, cv2.FONT_HERSHEY_SIMPLEX, scale, color, th, cv2.LINE_AA)


def card(lines, n):
    f = np.full((H, VW, 3), 28, np.uint8)
    for i, (s, sc) in enumerate(lines):
        (tw, _), _ = cv2.getTextSize(s, cv2.FONT_HERSHEY_SIMPLEX, sc, 2)
        text(f, s, ((VW - tw) // 2, 250 + 52 * i), sc, th=2 if sc > 0.8 else 1)
    return [f] * n


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--seed", type=int, default=104)
    ap.add_argument("--length", type=float, default=3.0)
    ap.add_argument("--detector", default="yolo", choices=["yolo", "oracle"])
    ap.add_argument("--out", default=f"{ROOT}/out/video/weeding_row.mp4")
    ap.add_argument("--small", action="store_true", help="record in the small test plot (worlds/build_world.py --small)")
    ap.add_argument("--weeds", type=int, default=120, help="weeds in the field (scale with area: ~36 for --small)")
    a = ap.parse_args()
    os.makedirs(os.path.dirname(a.out), exist_ok=True)
    name = f"_video_s{a.seed}"
    subprocess.run([sys.executable, f"{ROOT}/worlds/build_world.py", "--seed", str(a.seed), "--name", name, "--weeds", str(a.weeds)] + (["--small"] if a.small else []), check=True,
                   stdout=subprocess.DEVNULL)
    world, truth = f"{ROOT}/worlds/{name}.sdf", f"{ROOT}/worlds/{name}.json"
    s = open(world).read()
    wname = s.split('<world name="')[1].split('"')[0]
    s = s.replace("</world>", f"""<model name="chase"><static>true</static><pose>-2.3 -1 1.95 0 0.85 0.5</pose><link name="l">
<sensor name="c" type="camera"><always_on>1</always_on><update_rate>10</update_rate><topic>video/chase</topic>
<camera><horizontal_fov>1.0</horizontal_fov><image><width>{W}</width><height>{H}</height></image>
<clip><near>0.05</near><far>100</far></clip></camera></sensor></link></model></world>""")
    open(world, "w").write(s)

    ff = subprocess.Popen(["ffmpeg", "-y", "-loglevel", "error", "-f", "rawvideo", "-pix_fmt", "bgr24", "-s", f"{VW}x{H}",
                           "-r", str(FPS), "-i", "-", "-c:v", "libx264", "-pix_fmt", "yuv420p", "-crf", "22", a.out],
                          stdin=subprocess.PIPE)
    for f in card([("Paddy weeding robot - SIMULATION", 1.1), ("Gazebo Harmonic, 3x speed", 0.7),
                   ("firmware: SITL build of the ESP32 code (PID drive + arm, Wi-Fi WebSocket link)", 0.6),
                   (f"detector: {'YOLO11n trained on synthetic images' if a.detector == 'yolo' else 'ORACLE (truth boxes, not a detector)'}", 0.6),
                   ("not a field test", 0.6)], FPS * 4):
        ff.stdin.write(f.tobytes())

    node = Node(); frames = []; lock = threading.Lock()

    def on_img(m):
        with lock:
            frames.append(np.frombuffer(m.data, np.uint8).reshape(m.height, m.width, 3).copy())
    node.subscribe(GzImage, "video/chase", on_img)
    stats = dict(n=0)
    with SimRun(world, truth=truth, log=f"{ROOT}/out/video/run.jsonl", http=8092, cam_port=8093, udp=9120,
                out_dir=f"{ROOT}/out/video/logs") as sim:
        sim.wait_firmware()
        ph = Phone(a.detector, 4.0, cam="http://127.0.0.1:8093", ws_port=8092, truth=truth, state_fn=lambda: sim.state)
        ph.ws.send({"t": "mode", "m": "auto", "length": a.length})
        t0 = sim.sim_time(); done = {"v": False}
        th = threading.Thread(target=ph.run, kwargs=dict(until=lambda tel: (tel and tel["phase"] == "done")
                                                         or sim.sim_time() - t0 > 60 + 70 * a.length), daemon=True)
        th.start()
        cam = None; last_pose = 0.0
        while th.is_alive():
            st = sim.state
            if st and time.time() - last_pose > 0.1:                     # chase camera follows (smoothed)
                target = np.array([st["x"], st["y"], 0.35]); cam = target + CHASE if cam is None else 0.85 * cam + 0.15 * (target + CHASE)
                w, x, y, z = q_look(target + LOOK - cam)
                p = Pose(); p.name = "chase"; p.position.x, p.position.y, p.position.z = cam
                p.orientation.w, p.orientation.x, p.orientation.y, p.orientation.z = w, x, y, z
                node.request(f"/world/{wname}/set_pose", p, Pose, Boolean, 200)
                last_pose = time.time()
            with lock:
                batch, frames[:] = frames[:], []
            for f in batch:
                canvas = np.full((H, VW, 3), 28, np.uint8)
                img = canvas[:, :W]; img[:] = cv2.cvtColor(f, cv2.COLOR_RGB2BGR)
                pan = canvas[:, W:]                                      # right panel: the robot camera feed, full size
                text(pan, "robot camera feed + detections (phone app)", (12, 28), 0.6)
                if ph.last is not None:
                    rc, _, boxes = ph.last; rc = cv2.cvtColor(rc, cv2.COLOR_RGB2BGR).copy()
                    for b in boxes:
                        c = COL.get(b[0], (255, 255, 255))
                        cv2.rectangle(rc, (int(b[2]), int(b[3])), (int(b[4]), int(b[5])), c, 2)
                        text(rc, f"{CLASSES[b[0]].split('_')[0]} {b[1]:.2f}", (int(b[2]), max(12, int(b[3]) - 4)), 0.45, c)
                    pan[42:42 + 480, :640] = cv2.resize(rc, (640, 480))
                tel = ph.ws.telemetry or {}; s2 = sim.state or {}
                for i, (k, nm) in enumerate(((0, "rice"), (1, "barnyard grass"), (2, "broadleaf"), (3, "sedge"))):
                    x = 12 + 155 * i; cv2.rectangle(pan, (x, 545), (x + 16, 561), COL[k], 2); text(pan, nm, (x + 24, 559), 0.5)
                text(pan, f"weeds in the map: seen {tel.get('seen', 0)}   confirmed {tel.get('confirmed', 0)}", (12, 600), 0.55)
                text(pan, f"empty grasps (pull load < 1.5 N): {tel.get('empty', 0)}", (12, 632), 0.55)
                if tel.get("pull_n") is not None:
                    text(pan, f"last pull load: {tel['pull_n']:.1f} N", (12, 664), 0.55)
                text(pan, "boxes: stem base of each plant", (12, 700), 0.5, (170, 170, 170))
                wd = s2.get("weeds", {})
                text(img, "SIMULATION  3x", (16, 32), 0.8, (80, 220, 255), 2)
                text(img, f"t = {s2.get('t', 0) - t0:6.1f} s   mode {tel.get('mode', '-')}   phase {tel.get('phase', '-')}"
                          f"   cycle {tel.get('cycle', '-')}", (16, 64))
                text(img, f"pulled {tel.get('pulled', 0)}   failed {tel.get('failed', 0)}   in basket {wd.get('collected', 0)}"
                          f"   rice hit {s2.get('rice_hit', 0)}   energy {s2.get('energy_wh', 0):.2f} Wh   link "
                          f"{'ok' if tel.get('link', True) else 'LOST'}", (16, 92))
                if tel.get("event"):
                    text(img, f"event: {tel['event']}", (16, 120), 0.55, (180, 255, 180))
                ff.stdin.write(canvas.tobytes()); stats["n"] += 1
            time.sleep(0.02)
        sim.sleep_sim(1.0)
        final = dict(tel=ph.ws.telemetry, state={k: (sim.state or {}).get(k) for k in ("weeds", "rice_hit", "energy_wh", "t")})
    for f in card([("End of row - SIMULATION", 1.0),
                   (f"pulled {final['tel'].get('pulled')}, failed {final['tel'].get('failed')}, empty grasps {final['tel'].get('empty')}, "
                    f"rice plants hit {final['state']['rice_hit']}", 0.7),
                   (f"sim time {final['state']['t'] - t0:.0f} s, energy {final['state']['energy_wh']:.2f} Wh", 0.7)], FPS * 3):
        ff.stdin.write(f.tobytes())
    ff.stdin.close(); ff.wait()
    os.remove(world); os.remove(truth)
    json.dump(final, open(a.out.replace(".mp4", ".json"), "w"), indent=1)
    print("video", a.out, "frames", stats["n"], json.dumps(final))


if __name__ == "__main__":
    main()

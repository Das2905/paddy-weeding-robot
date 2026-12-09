"""Open a field in the Gazebo window with the robot, the SITL firmware and the phone app (SIMULATION).

  ./run.sh python tools/demo.py --small                 # small test plot; drive it from the app at http://localhost:8080
  ./run.sh python tools/demo.py --small --auto 3        # ... and let the virtual phone run 3 m of auto weeding

Closing the Gazebo window (or Ctrl-C) stops everything.
"""
import argparse, os, subprocess, sys, threading, time
from gz.msgs10.boolean_pb2 import Boolean
from gz.msgs10.stringmsg_pb2 import StringMsg
from gz.msgs10.vector3d_pb2 import Vector3d
sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
from sim.launch import SimRun, ROOT
from task.phone import Phone


def follow(node, timeout=60):
    """the Gazebo view follows the robot from behind and above, looking down at the crop (like the videos)"""
    off = Vector3d(); off.x, off.y, off.z = -0.9, -0.75, 1.6
    tgt = StringMsg(); tgt.data = "robot"
    t0 = time.time()
    while time.time() - t0 < timeout:                    # the GUI's services appear once its window is up
        ok, _ = node.request("/gui/follow", tgt, StringMsg, Boolean, 1000)   # target first: following resets the offset
        if ok:
            time.sleep(1.0)
            node.request("/gui/follow/offset", off, Vector3d, Boolean, 1000)
            return True
        time.sleep(1)
    print("Gazebo window did not answer: camera follow not set", flush=True)
    return False


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--small", action="store_true", help="small test plot (4 m x 1.5 m planted, 6 rows)")
    ap.add_argument("--seed", type=int, default=105)
    ap.add_argument("--weeds", type=int, default=None, help="default: 36 on the small plot, 120 on the full field")
    ap.add_argument("--auto", type=float, default=0.0, help="metres of auto row run by the virtual phone (0: none, use the app)")
    ap.add_argument("--detector", default="yolo", choices=["yolo", "oracle"])
    ap.add_argument("--port", type=int, default=8080, help="app port (camera port + 1)")
    a = ap.parse_args()
    weeds = a.weeds or (36 if a.small else 120)
    name = f"_demo_s{a.seed}"
    subprocess.run([sys.executable, f"{ROOT}/worlds/build_world.py", "--seed", str(a.seed), "--name", name,
                    "--weeds", str(weeds)] + (["--small"] if a.small else []), check=True)
    world = f"{ROOT}/worlds/{name}.sdf"
    with SimRun(world, gui=True, gui_config=f"{ROOT}/tools/demo_gui.config", http=a.port, cam_port=a.port + 1, udp=9100 + 2 * (a.port - 8080),
                out_dir=f"{ROOT}/out/demo/logs") as sim:
        sim.wait_firmware()
        print(f"SIMULATION running. Phone app: http://localhost:{a.port}", flush=True)
        threading.Thread(target=follow, args=(sim.node,), daemon=True).start()
        if a.auto > 0:
            ph = Phone(a.detector, 4.0, cam=f"http://127.0.0.1:{a.port + 1}", ws_port=a.port,
                       truth=world.replace(".sdf", ".json"), state_fn=lambda: sim.state)
            ph.ws.send({"t": "mode", "m": "auto", "length": a.auto})
            threading.Thread(target=ph.run, kwargs=dict(until=lambda tel: tel and tel["phase"] == "done"), daemon=True).start()
        gui = next(p for n, p, _ in sim.procs if n == "gui")
        try:
            while gui.poll() is None:
                time.sleep(1)
        except KeyboardInterrupt:
            pass


if __name__ == "__main__":
    main()

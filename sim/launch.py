"""Start and stop one simulation run: Gazebo server (optionally the GUI), the SITL firmware and the camera server.

    with SimRun("worlds/paddy.sdf", log="out/run.jsonl") as sim:
        sim.wait_firmware(); ...                      # sim.state: latest weeder/state message (dict)

Every process is stopped when the block ends (also on errors). Run inside ./run.sh (Gazebo paths and partition).
"""
import json, os, signal, subprocess, sys, threading, time
from gz.transport13 import Node
from gz.msgs10.stringmsg_pb2 import StringMsg

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
_NODE = None; _CURRENT = [None]       # one transport node per process: re-subscribing for a second run could miss messages


def _on_state(m):
    run = _CURRENT[0]
    if run is not None:
        run._on_state(m)


class SimRun:
    def __init__(self, world, truth=None, log=None, gui=False, camera=True, firmware=True, http=8080, cam_port=8081,
                 variant=None, out_dir=None, extra_env=None, udp=9100, gui_config=None):
        self.world = os.path.join(ROOT, world) if not os.path.isabs(world) else world
        self.truth = truth or self.world.replace(".sdf", ".json")
        self.log, self.gui, self.camera, self.firmware = log, gui, camera, firmware
        self.http, self.cam_port, self.variant = http, cam_port, variant
        self.out_dir = out_dir or os.path.join(ROOT, "out", "logs")
        self.extra_env = extra_env or {}
        self.gui_config = gui_config
        self.udp = udp                                   # firmware listens on udp, the world system on udp + 1
        self.procs = []; self.state = {}; self._lock = threading.Lock()

    def _on_state(self, m):
        d = json.loads(m.data)
        with self._lock:
            self.state = d

    def __enter__(self):
        os.makedirs(self.out_dir, exist_ok=True)
        env = dict(os.environ, WEEDER_TRUTH=self.truth, WEEDER_FW_PORT=str(self.udp), WEEDER_SIM_PORT=str(self.udp + 1),
                   **self.extra_env)
        if self.log:
            if os.path.exists(self.log):
                os.remove(self.log)
            env["WEEDER_LOG"] = self.log
        if self.variant:
            env["WEEDER_VARIANT"] = self.variant
        global _NODE
        if _NODE is None:
            _NODE = Node(); _NODE.subscribe(StringMsg, "weeder/state", _on_state)
        self.node = _NODE; _CURRENT[0] = self
        self._start("gz", ["gz", "sim", "-s", "-r", self.world], env)
        if self.gui:
            self._start("gui", ["gz", "sim", "-g"] + (["--gui-config", self.gui_config] if self.gui_config else []), env)
        if self.firmware:
            self._start("fw", [os.path.join(ROOT, "build/fw/weeder_sitl"), "--app", os.path.join(ROOT, "app"), "--http", str(self.http),
                                "--fw-port", str(self.udp), "--sim-port", str(self.udp + 1)], env)
        if self.camera:
            self._start("cam", [sys.executable, os.path.join(ROOT, "sim/camera_server.py"), "--port", str(self.cam_port)], env)
        return self

    def _start(self, name, cmd, env):
        f = open(os.path.join(self.out_dir, f"{name}.log"), "w")
        p = subprocess.Popen(cmd, env=env, stdout=f, stderr=subprocess.STDOUT, cwd=ROOT, start_new_session=True)
        self.procs.append((name, p, f))

    def wait_firmware(self, timeout=90):
        t0 = time.time()
        while time.time() - t0 < timeout:
            if self.state.get("fw"):
                return True
            for name, p, _ in self.procs:
                if p.poll() is not None:
                    raise RuntimeError(f"{name} exited with {p.returncode} (see {self.out_dir}/{name}.log)")
            time.sleep(0.1)
        raise TimeoutError("firmware did not connect to the simulation")

    def sim_time(self):
        return self.state.get("t", 0.0)

    def sleep_sim(self, dt, poll=0.02):
        t1 = self.sim_time() + dt
        while self.sim_time() < t1:
            time.sleep(poll)

    def __exit__(self, *exc):
        _CURRENT[0] = None
        for name, p, f in reversed(self.procs):
            if p.poll() is None:
                try:
                    os.killpg(p.pid, signal.SIGTERM)
                except ProcessLookupError:
                    pass
        for name, p, f in reversed(self.procs):
            try:
                p.wait(15)
            except subprocess.TimeoutExpired:
                os.killpg(p.pid, signal.SIGKILL); p.wait(5)
            f.close()
        return False

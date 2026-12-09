"""Traction study in simulation: lugged vs smooth wheels on flat mud and on a 5 % grade, against the calculation.

For each case the robot is driven in manual mode (v = 0.25 m/s, straight) through the phone link for 14 s of
simulated time; speed, wheel slip and power are averaged over the last 7 s. The grade is made by tilting gravity
(the field stays flat, the robot "climbs" towards +x). A turn-in-place test (w = 0.35 rad/s) runs on flat mud.

  ./run.sh python study/traction_sim.py            -> out/traction/traction.json + printed table (label: Sim / Calc)
"""
import json, math, os, re, subprocess, sys, threading, time
import numpy as np
sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
from sim.launch import SimRun, ROOT
from task.wsclient import WsClient
from study import terramechanics as tm

V_CMD, W_CMD, T_RUN, T_AVG = 0.25, 0.35, 14.0, 7.0


def make_world(variant, grade):
    name = f"_trac_{variant}"
    subprocess.run([sys.executable, f"{ROOT}/worlds/build_world.py", "--seed", "1", "--weeds", "0", "--name", name,
                    "--variant", variant], check=True, stdout=subprocess.DEVNULL)
    path = f"{ROOT}/worlds/{name}.sdf"
    if grade:
        th = math.atan(grade)
        s = open(path).read()
        s = re.sub(r"(<world name=\"[^\"]+\">)", rf"\1<gravity>{-9.80665 * math.sin(th):.5f} 0 {-9.80665 * math.cos(th):.5f}</gravity>", s, 1)
        path = f"{ROOT}/worlds/{name}_g{int(grade * 100)}.sdf"
        open(path, "w").write(s)
    return path, f"{ROOT}/worlds/{name}.json"


def drive(sim, ws, v, w, T):
    """send drive commands at 20 Hz (like the app's joystick) for T s of sim time; return the state samples"""
    t0 = sim.sim_time(); samples = []
    while sim.sim_time() - t0 < T:
        ws.send({"t": "drive", "v": v, "w": w}); ws.send({"t": "ping", "id": 0})
        samples.append(dict(sim.state)); time.sleep(0.05)
    ws.send({"t": "drive", "v": 0, "w": 0})
    return [s for s in samples if s.get("t", 0) - t0 >= T - T_AVG]


def straight(sim, ws, r_eff):
    S = drive(sim, ws, V_CMD, 0.0, T_RUN)
    t = np.array([s["t"] for s in S]); x = np.array([s["x"] for s in S]); y = np.array([s["y"] for s in S])
    v = float(np.hypot(x[-1] - x[0], y[-1] - y[0]) / (t[-1] - t[0]))
    om = float(np.mean([np.mean(np.abs(s["wheels"])) for s in S]))
    slip = 1 - v / (om * r_eff) if om > 1e-3 else None
    P = float(np.mean([s["power_w"] for s in S])); duty = float(np.mean([np.mean(np.abs(s["duty_w"])) for s in S]))
    return dict(v=round(v, 3), wheel_omega=round(om, 3), slip=round(slip, 3) if slip is not None else None,
                power_w=round(P, 1), duty=round(duty, 2), stalled=v < 0.02)


def turn(sim, ws):
    S = drive(sim, ws, 0.0, W_CMD, 10.0)
    t = np.array([s["t"] for s in S]); yaw = np.unwrap([s["yaw"] for s in S])
    return dict(w=round(float((yaw[-1] - yaw[0]) / (t[-1] - t[0])), 3),
                drift_m=round(float(np.hypot(S[-1]["x"] - S[0]["x"], S[-1]["y"] - S[0]["y"])), 3),
                duty=round(float(np.mean([np.mean(np.abs(s["duty_w"])) for s in S])), 2))


def main():
    import argparse
    ap = argparse.ArgumentParser(); ap.add_argument("--only", nargs="*", help="cases like smooth_5 (others kept from the last run)")
    a = ap.parse_args()
    out = f"{ROOT}/out/traction"; os.makedirs(out, exist_ok=True)
    P = tm.sim_params(); W = tm.MASS * tm.G / 4
    res = dict(label="Sim (Gazebo) vs Calc (study/terramechanics.py)", v_cmd=V_CMD, w_cmd=W_CMD,
               sim={}, calc=dict(required_traction_N_flat=round(4 * tm.wheel(W, True)["R_c"], 1),
                         required_traction_N_5pct=round(tm.required_traction(), 1),
                         **{f"max_traction_N_{k}": round(4 * P[k]["mu"] * W, 1) for k in P}))
    old = f"{out}/traction.json"
    if a.only and os.path.exists(old):
        res["sim"] = json.load(open(old))["sim"]
    for variant in ("lugged", "smooth"):
        for grade in (0.0, 0.05):
            if a.only and f"{variant}_{int(grade * 100)}" not in a.only:
                continue
            world, truth = make_world(variant, grade)
            with SimRun(world, truth=truth, camera=False, variant=variant, log=f"{out}/{variant}_g{int(grade * 100)}.jsonl",
                        http=8090, udp=9110, out_dir=f"{out}/logs") as sim:
                sim.wait_firmware(); ws = WsClient(port=8090)
                ws.send({"t": "mode", "m": "manual"}); sim.sleep_sim(1.0)
                r = dict(straight=straight(sim, ws, P[variant]["r_eff"]))
                if grade == 0:
                    sim.sleep_sim(2.0); r["turn"] = turn(sim, ws)
                r["fault"] = (ws.telemetry or {}).get("fault")
            res["sim"][f"{variant}_{int(grade * 100)}pct"] = r
            print(variant, f"{grade:.0%}", json.dumps(r), flush=True)
            if grade:
                os.remove(world)
    json.dump(res, open(f"{out}/traction.json", "w"), indent=1)
    c = res["calc"]
    print(f"\nCalc: needed {c['required_traction_N_flat']} N flat / {c['required_traction_N_5pct']} N on 5 %; "
          f"available lugged {c['max_traction_N_lugged']} N, smooth {c['max_traction_N_smooth']} N")
    print(f"{'case':<14}{'v m/s':>8}{'slip':>8}{'P W':>8}{'duty':>7}  (Sim, v_cmd {V_CMD})")
    for k, r in res["sim"].items():
        s = r["straight"]
        print(f"{k:<14}{s['v']:>8}{str(s['slip']):>8}{s['power_w']:>8}{s['duty']:>7}" + ("  STALLED" if s["stalled"] else ""))


if __name__ == "__main__":
    main()

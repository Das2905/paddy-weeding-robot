"""Evaluate the whole weeding chain in simulation on fields the detector never saw (seeds 101+).

For each seed: build the field, start Gazebo + SITL firmware + camera server, let the virtual phone run the detector
and start one auto row, then score the run against the simulator's ground truth (world .json + the event log).

  ./run.sh python task/evaluate.py --seeds 101 102 103 --length 5 [--detector yolo|oracle] [--blackout 20]

Scored weeds ("in band"): stem within WORK_Y (0.25 m, the strip between the wheels) of the lane centre line and between the first and the last
position of the work band along the row (robot x + 0.42 m at the start, robot x + STOP_X 0.56 m at the end).
Every number written here is a SIMULATION result (out/eval/<tag>.json, summary in out/eval/summary_<tag>.json).
"""
import argparse, json, os, subprocess, sys, threading, time
import numpy as np
sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
from sim.launch import SimRun, ROOT
from task.phone import Phone

WORK_Y, WORK_X_MIN, STOP_X = 0.25, 0.42, 0.56


def build(seed, lane, name):
    subprocess.run([sys.executable, f"{ROOT}/worlds/build_world.py", "--seed", str(seed), "--name", name,
                    "--start", "-0.9", str(lane)], check=True, stdout=subprocess.DEVNULL)
    return f"worlds/{name}.sdf", f"{ROOT}/worlds/{name}.json"


def read_log(path):
    states, events = [], []
    for line in open(path):
        d = json.loads(line)
        (events if "event" in d else states).append(d)
    return states, events


def score(truth, states, events, lane, tel, wall, frames, lat, link):
    x0, x1 = states[0]["x"], states[-1]["x"]
    band = [w for w in truth["weeds"] if abs(w["y"] - lane) < WORK_Y and x0 + WORK_X_MIN <= w["x"] <= x1 + STOP_X]
    names = {w["name"] for w in band}
    by = {}
    for e in events:
        if "weed" in e:
            by.setdefault(e["weed"], []).append(e["event"])
    outcome = {}
    for n in names:
        ev = by.get(n, [])
        outcome[n] = ("collected" if "collected" in ev else "dropped" if "dropped" in ev else
                      "not_uprooted" if "grasp" in ev else "untouched")
    count = lambda k: sum(1 for v in outcome.values() if v == k)
    grasps = [e for e in events if e["event"] == "grasp"]
    miss = [e["miss_mm"] for e in grasps]
    off_band = sorted({e["weed"] for e in events if e["event"] == "collected"} - names)
    T = states[-1]["t"] - states[0]["t"]; E = states[-1]["energy_wh"] - states[0]["energy_wh"]
    n_col = count("collected")
    return dict(
        band_weeds=len(names), collected=n_col, dropped=count("dropped"), not_uprooted=count("not_uprooted"),
        untouched=count("untouched"), removal_rate=round(n_col / len(names), 3) if names else None,
        collected_outside_band=len(off_band),
        grasps=len(grasps), grasp_empty=sum(e["event"] == "grasp_empty" for e in events),
        grasp_miss_mm_median=round(float(np.median(miss)), 1) if miss else None,
        grasp_miss_mm_max=round(float(np.max(miss)), 1) if miss else None,
        rice_crushed=sum(e["event"] == "rice_crushed" for e in events),
        rice_gripped=sum(e["event"] == "rice_gripped" for e in events),
        row_m=round(x1 - x0, 3), lateral_dev_max_m=round(max(abs(s["y"] - lane) for s in states), 3),
        sim_s=round(T, 1), wall_s=round(wall, 1), energy_wh=round(E, 3),
        s_per_weed=round(T / n_col, 1) if n_col else None, wh_per_weed=round(E / n_col, 4) if n_col else None,
        fw=dict(pulled=tel.get("pulled"), failed=tel.get("failed"), missed=tel.get("missed"), empty=tel.get("empty"), link_lost=tel.get("link_lost"),
                phase=tel.get("phase"), fault=tel.get("fault")),
        phone=dict(frames=frames, det_ms_median=round(1e3 * float(np.median(lat)), 1) if lat else None),
        link=link, untouched_weeds=sorted(n for n, v in outcome.items() if v == "untouched"))


def run_one(seed, lane, length, detector, fps, blackout, out_dir, gui=False, port=8080):
    tag = f"s{seed}_lane{lane:+.1f}_{detector}"
    world, truth_path = build(seed, lane, f"_eval_s{seed}")
    log = f"{out_dir}/{tag}.jsonl"
    link = None
    with SimRun(world, truth=truth_path, log=log, gui=gui, http=port, cam_port=port + 1, udp=9100 + 2 * (port - 8080),
                out_dir=f"{out_dir}/logs") as sim:
        sim.wait_firmware()
        ph = Phone(detector, fps, cam=f"http://127.0.0.1:{port + 1}", ws_port=port, truth=truth_path, state_fn=lambda: sim.state)
        t_w = time.time(); t_s = sim.sim_time()
        ph.ws.send({"t": "mode", "m": "auto", "length": length})
        link = {}
        if blackout:            # from sim time t_s + blackout, at the next "drive" phase, the phone is silent for 3 s (sim)
            bo = {"t0": None, "samples": []}

            def mute():
                t = sim.sim_time() - t_s; tel = ph.ws.telemetry or {}
                if bo["t0"] is None and t >= blackout and tel.get("phase") == "drive" and abs(tel.get("v", 0)) > 0.1:
                    bo["t0"] = t
                return bo["t0"] is not None and t < bo["t0"] + 3.0

            def watch():                             # telemetry + true pose around the blackout
                while not ph.stop:
                    tel = ph.ws.telemetry or {}; st = sim.state or {}
                    if bo["t0"] is not None and st.get("t", 0) - t_s < bo["t0"] + 5.0:
                        bo["samples"].append((st.get("t", 0) - t_s, tel.get("link"), st.get("x"), st.get("y")))
                    time.sleep(0.02)
            ph.mute = mute
            threading.Thread(target=watch, daemon=True).start()

        pulls = []                                     # (sim t, firmware event, measured pull load N)
        last_ev = [None]

        def until(tel):
            if tel:
                c = (tel.get("pulled"), tel.get("empty"), tel.get("failed"))
                if last_ev[0] is not None and c != last_ev[0]:
                    pulls.append((round(sim.sim_time(), 2), tel.get("event"), tel.get("pull_n")))
                last_ev[0] = c
            return (tel and tel["phase"] == "done") or (tel and tel["mode"] == "fault") or sim.sim_time() - t_s > 60 + 70 * length
        ph.run(until=until)
        sim.sleep_sim(1.0)
        tel = ph.ws.telemetry or {}
        ph.stop = True
        if blackout and bo["t0"] is not None:
            S = [x for x in bo["samples"] if x[2] is not None]; t0 = bo["t0"]
            lost = next((t for t, l, *_ in S if l is False), None)
            back = next((t for t, l, *_ in S if lost is not None and t > lost and l), None)
            xy = np.array([(t, x, y) for t, _, x, y in S])
            sp = np.hypot(np.diff(xy[:, 1]), np.diff(xy[:, 2])) / np.maximum(np.diff(xy[:, 0]), 1e-3)
            moving = xy[1:][sp > 0.02]                                  # samples where it moved faster than 2 cm/s
            still = next((t for t, *_ in moving[::-1] if t < t0 + 3.0), None) if len(moving) else None
            i0 = np.argmin(np.abs(xy[:, 0] - t0)); i1 = np.argmin(np.abs(xy[:, 0] - (t0 + 3.0)))
            link.update(silent_from_s=round(t0, 2), silent_s=3.0,
                        fw_link_lost_after_s=round(lost - t0, 2) if lost is not None else None,
                        last_motion_after_s=round(still - t0, 2) if still is not None else None,
                        travel_while_silent_m=round(float(np.hypot(*(xy[i1, 1:] - xy[i0, 1:]))), 3),
                        fw_link_back_after_resume_s=round(back - t0 - 3.0, 2) if back is not None else None)
        wall = time.time() - t_w; frames, lat = ph.frames, ph.lat
    states, events = read_log(log)
    truth = json.load(open(truth_path))
    res = dict(tag=tag, seed=seed, lane=lane, detector=detector, length=length, fw_pulls=pulls, **score(truth, states, events, lane, tel, wall, frames, lat, link))
    json.dump(res, open(f"{out_dir}/{tag}.json", "w"), indent=1)
    return res


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--seeds", type=int, nargs="+", default=[101, 102, 103])
    ap.add_argument("--lane", type=float, default=0.0)
    ap.add_argument("--length", type=float, default=5.0)
    ap.add_argument("--detector", default="yolo", choices=["yolo", "oracle"])
    ap.add_argument("--fps", type=float, default=4.0)
    ap.add_argument("--blackout", type=float, default=0.0, help="sim time (s) after the start at which the phone goes silent for 2 s")
    ap.add_argument("--gui", action="store_true")
    ap.add_argument("--port", type=int, default=8080, help="app port (camera port + 1, UDP 9100 + 2 x offset)")
    ap.add_argument("--out", default=f"{ROOT}/out/eval")
    a = ap.parse_args()
    os.makedirs(a.out, exist_ok=True)
    runs = []
    for s in a.seeds:
        r = run_one(s, a.lane, a.length, a.detector, a.fps, a.blackout, a.out, a.gui, a.port)
        runs.append(r)
        print(json.dumps({k: v for k, v in r.items() if k != "untouched_weeds"}), flush=True)
    tot = lambda k: sum(r[k] for r in runs)
    band, col = tot("band_weeds"), tot("collected")
    summary = dict(label="Sim", detector=a.detector, seeds=a.seeds, runs=len(runs), band_weeds=band, collected=col,
                   removal_rate=round(col / band, 3) if band else None, dropped=tot("dropped"), not_uprooted=tot("not_uprooted"),
                   untouched=tot("untouched"), grasp_empty=tot("grasp_empty"), rice_crushed=tot("rice_crushed"),
                   rice_gripped=tot("rice_gripped"), row_m=round(tot("row_m"), 2), sim_s=round(tot("sim_s"), 1),
                   energy_wh=round(tot("energy_wh"), 3), s_per_weed=round(tot("sim_s") / col, 1) if col else None,
                   wh_per_weed=round(tot("energy_wh") / col, 4) if col else None)
    tag = a.detector + ("_blackout" if a.blackout else "")
    json.dump(dict(summary=summary, runs=runs), open(f"{a.out}/summary_{tag}.json", "w"), indent=1)
    print("SUMMARY", json.dumps(summary))


if __name__ == "__main__":
    main()

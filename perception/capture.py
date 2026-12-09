"""Capture an auto-labelled weed dataset in simulation (YOLO format).

For each world (random seed, weed density and sun) the robot is teleported along every lane (sim/weeder_system.py
capture mode, no firmware), the arm parked or somewhere in the view. For each pose one RGB frame and the matching
semantic segmentation frame are taken. Labels: one box per plant centred on its stem base (sim/camgeom.stem_box,
exact from the world truth); a plant is labelled only if at least VIS_MIN of its surface sample points that fall
in the image show its class in the segmentation (not hidden by the arm, the robot or other plants).

  ./run.sh python perception/capture.py --seeds 11 12 13 --split train
  ./run.sh python perception/capture.py --seeds 51 --split val
"""
import argparse, json, math, os, sys, threading, time
import numpy as np
from PIL import Image as PILImage
ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, ROOT)
from gz.msgs10.image_pb2 import Image
from sim.launch import SimRun
from sim import camgeom as cg

CLASSES = ["rice", "barnyard_grass", "broadleaf", "sedge"]
SEG_LABEL = {"rice": 1, "barnyard_grass": 2, "broadleaf": 3, "sedge": 4}
VIS_MIN = 0.20


def plant_list(T, V):
    out = []
    for kind, lst in (("rice", T["rice"]), ("weed", T["weeds"])):
        for p in lst:
            sp = "rice" if kind == "rice" else p["species"]
            v = V[p["variant"]]; P = np.array(v["sample"]) * p["scale"]
            c, s = math.cos(p["yaw"]), math.sin(p["yaw"])
            P = P @ np.array([[c, s, 0], [-s, c, 0], [0, 0, 1]]) + np.array([p["x"], p["y"], T["mud_z"]])
            out.append((CLASSES.index(sp), SEG_LABEL[sp], np.array([p["x"], p["y"], T["mud_z"]]), P))
    return out


def labels_for(plants, pose, seg):
    rows = []
    for cls, lab, stem, P in plants:
        b = cg.stem_box(stem, pose)
        if b is None or b[0] <= 1 or b[1] <= 1 or b[2] >= cg.W - 2 or b[3] >= cg.H - 2:
            continue
        uv = cg.world_to_pixel(P, pose)
        if uv is None:
            continue
        u, v = np.round(uv[0]).astype(int), np.round(uv[1]).astype(int)
        m = (u >= 0) & (u < cg.W) & (v >= 0) & (v < cg.H)
        if m.sum() < 8:
            continue
        if (seg[v[m], u[m]] == lab).mean() < VIS_MIN:
            continue
        x1, y1, x2, y2 = b
        rows.append(f"{cls} {(x1 + x2) / 2 / cg.W:.6f} {(y1 + y2) / 2 / cg.H:.6f} {(x2 - x1) / cg.W:.6f} {(y2 - y1) / cg.H:.6f}")
    return rows


def capture_world(seed, split, out, rng):
    name = f"_data_s{seed}"
    weeds = int(rng.integers(60, 170)); elev = rng.uniform(28, 78); az = rng.uniform(0, 360); inten = rng.uniform(0.85, 1.4)
    os.system(f"{sys.executable} {ROOT}/worlds/build_world.py --seed {seed} --weeds {weeds} --name {name} --data "
              f"--sun-elev {elev:.1f} --sun-az {az:.1f} --sun-int {inten:.2f} > /dev/null")
    T = json.load(open(f"{ROOT}/worlds/{name}.json")); V = json.load(open(f"{ROOT}/models/paddy_plants/variants.json"))
    plants = plant_list(T, V)
    frames = {}; lock = threading.Lock()

    def cb(kind):
        def f(m):
            st = round(m.header.stamp.sec + m.header.stamp.nsec * 1e-9, 3)
            a = np.frombuffer(m.data, np.uint8).reshape(m.height, m.width, 3)
            with lock:
                frames.setdefault(st, {})[kind] = a.copy() if kind == "rgb" else a[..., 0].copy()
                for k in [k for k in frames if k < st - 3.0]:
                    del frames[k]
        return f
    n_img = n_box = 0
    os.makedirs(f"{out}/images/{split}", exist_ok=True); os.makedirs(f"{out}/labels/{split}", exist_ok=True)
    with SimRun(f"worlds/{name}.sdf", firmware=False, camera=False, extra_env={"WEEDER_CAPTURE": "1"},
                out_dir=f"{ROOT}/out/logs/capture") as sim:
        sim.node.subscribe(Image, "weeder/camera", cb("rgb")); sim.node.subscribe(Image, "weeder/seg/labels_map", cb("seg"))
        done = -1; t0 = time.time()
        while time.time() - t0 < 900:
            st = sim.state; cap = st.get("cap")
            if not cap:
                time.sleep(0.1); continue
            if cap["i"] > done and st["t"] >= cap["set_t"] + 0.35:
                with lock:
                    ok = [k for k, v in frames.items() if k >= cap["set_t"] + 0.30 and "rgb" in v and "seg" in v]
                    if not ok:
                        continue
                    k = min(ok); rgb, seg = frames[k]["rgb"], frames[k]["seg"]
                pose = dict(x=st["x"], y=st["y"], z=st["z"], yaw=st["yaw"])
                rows = labels_for(plants, pose, seg)
                stem = f"s{seed}_{cap['i']:04d}"
                PILImage.fromarray(rgb).save(f"{out}/images/{split}/{stem}.jpg", quality=92)
                open(f"{out}/labels/{split}/{stem}.txt", "w").write("\n".join(rows) + ("\n" if rows else ""))
                n_img += 1; n_box += len(rows); done = cap["i"]
                if done + 1 >= cap["n"]:
                    break
            time.sleep(0.05)
    print(f"seed {seed}: {n_img} images, {n_box} boxes ({weeds} weeds, sun {elev:.0f} deg / {az:.0f} deg x{inten:.2f})", flush=True)
    os.remove(f"{ROOT}/worlds/{name}.sdf")
    return n_img, n_box


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--seeds", type=int, nargs="+", required=True)
    ap.add_argument("--split", default="train")
    ap.add_argument("--out", default=f"{ROOT}/dataset")
    a = ap.parse_args()
    rng = np.random.default_rng(sum(a.seeds))
    for s in a.seeds:
        capture_world(s, a.split, a.out, rng)
    open(f"{a.out}/data.yaml", "w").write(f"path: {a.out}\ntrain: images/train\nval: images/val\nnames:\n" +
                                          "".join(f"  {i}: {c}\n" for i, c in enumerate(CLASSES)))


if __name__ == "__main__":
    main()

"""Generate the flooded paddy world: mud + standing water, transplanted rice (rows 25 cm, hills 20 cm), three weed
types between and within the rows, bunds, neighbouring paddies and a tree line.

  python worlds/build_world.py                       -> worlds/paddy.sdf + worlds/paddy.json (truth)
  python worlds/build_world.py --seed 7 --weeds 90 --name paddy_s7 --variant smooth --data

Every rice hill and every weed is its own model (shared mesh variants) with a Label (rice 1, weeds 2/3/4), so a
segmentation camera can label the dataset. Weeds are gravity-free, collision-free bodies that the simulation can
move when the gripper pulls one out (sim/weeder_system.py).
"""
import argparse, json, math, os, sys
import numpy as np
from PIL import Image, ImageFilter
HERE = os.path.dirname(os.path.abspath(__file__)); ROOT = os.path.dirname(HERE)
sys.path.insert(0, HERE)
import plants

PL = f"{ROOT}/models/paddy_plants"
MUD_Z, WATER_Z = 0.030, 0.065                  # world z of the mud surface and of the water surface
ROW_DY, HILL_DX = 0.25, 0.20
FIELD = dict(x0=0.0, length=8.0, rows=10)      # planted area
MUD = dict(x0=-2.0, x1=10.0, y0=-1.6, y1=1.6)   # flooded mud inside the bunds
SMALL_FIELD = dict(x0=0.0, length=4.0, rows=6)          # --small: a 4 m x 1.5 m test plot (6 rows)
SMALL_MUD = dict(x0=-1.7, x1=5.0, y0=-1.1, y1=1.1)
LABEL = {"rice": 1, "barnyard_grass": 2, "broadleaf": 3, "sedge": 4}
N_VAR = {"rice": 16, "barnyard_grass": 10, "broadleaf": 10, "sedge": 10}


def build_meshes(seed=11):
    os.makedirs(f"{PL}/meshes", exist_ok=True)
    rng = np.random.default_rng(seed); info = {}
    for sp, n in N_VAR.items():
        fn = plants.rice_hill if sp == "rice" else plants.SPECIES[sp]
        for i in range(n):
            m, H = fn(rng); name = f"{sp}_{i:02d}"
            m.save(f"{PL}/meshes/{name}", name, plants.MATERIALS)
            P = m.points(); r = float(np.max(np.hypot(P[:, 0], P[:, 1])))
            # 64 surface points for projecting labels / footprints
            idx = rng.choice(len(P), size=min(64, len(P)), replace=False)
            info[name] = dict(species=sp, height=round(float(P[:, 2].max()), 3), radius=round(r, 3),
                              sample=np.round(P[idx], 4).tolist())
    json.dump(info, open(f"{PL}/variants.json", "w"))
    open(f"{PL}/model.config", "w").write('<?xml version="1.0"?><model><name>paddy_plants</name><version>1.0</version>'
                                           '<sdf version="1.9">model.sdf</sdf><description>mesh library</description></model>\n')
    open(f"{PL}/model.sdf", "w").write('<?xml version="1.0"?><sdf version="1.9"><model name="paddy_plants"><static>true</static>'
                                        '<link name="l"/></model></sdf>\n')
    return info


def textures():
    os.makedirs(f"{HERE}/media", exist_ok=True)
    rng = np.random.default_rng(3); N = 1024

    def noise(scale, octaves=5):
        out = np.zeros((N, N))
        for o in range(octaves):
            s = max(2, int(scale * 2 ** o)); g = rng.random((s, s))
            img = Image.fromarray((g * 255).astype(np.uint8)).resize((N, N), Image.BICUBIC)
            out += np.asarray(img, float) / 255 / 2 ** o
        return out / out.max()
    n1, n2 = noise(6), noise(32, 3)
    wet = (n1 > 0.55).astype(float)
    base = np.array([0.33, 0.26, 0.18])
    img = base[None, None, :] * (0.75 + 0.35 * n2[..., None]) * (1 - 0.25 * wet[..., None])
    # straw stubble from the last harvest + small clods
    for _ in range(900):
        x, y = rng.integers(0, N, 2); L = rng.integers(8, 30); a = rng.uniform(0, math.pi)
        for t in range(L):
            xi, yi = int(x + t * math.cos(a)) % N, int(y + t * math.sin(a)) % N
            img[yi, xi] = [0.55, 0.47, 0.30]
    Image.fromarray((np.clip(img, 0, 1) * 255).astype(np.uint8)).filter(ImageFilter.GaussianBlur(0.6)).save(f"{HERE}/media/mud.png")
    g = noise(10, 4)
    bund = np.array([0.36, 0.30, 0.20])[None, None, :] * (0.7 + 0.4 * g[..., None])
    grass = np.array([0.30, 0.45, 0.16])[None, None, :] * (0.7 + 0.4 * noise(40, 3)[..., None])
    mix = (noise(8, 3) > 0.45)[..., None]
    Image.fromarray((np.clip(np.where(mix, grass, bund), 0, 1) * 255).astype(np.uint8)).save(f"{HERE}/media/bund.png")
    # far rice carpet seen across the neighbouring fields
    r = np.array([0.20, 0.45, 0.14])[None, None, :] * (0.65 + 0.5 * noise(64, 3)[..., None])
    rows = (np.sin(np.arange(N) / N * 2 * math.pi * 48) > -0.2)[None, :, None]
    water = np.array([0.30, 0.30, 0.25])[None, None, :]
    Image.fromarray((np.clip(np.where(rows, r, water), 0, 1) * 255).astype(np.uint8)).save(f"{HERE}/media/rice_far.png")


def merged_trees(rng, path):
    """distant tree line + coconut palms, one merged OBJ"""
    m = plants.Mesh()
    for side in (-1, 1):
        for x in np.arange(-14, 24, 1.6):
            y = side * rng.uniform(11, 14); h = rng.uniform(3, 7)
            if rng.random() < 0.3:                                    # palm
                top = np.array([x, y, h * 1.4])
                for k in range(6):
                    p = np.array([x, y, 0]) + (top - np.array([x, y, 0])) * np.linspace(0, 1, 2)[:, None]
                ring = [np.array([x + 0.15 * math.cos(a), y + 0.15 * math.sin(a), 0]) for a in np.linspace(0, 6.28, 6, endpoint=False)]
                for a in range(6):
                    b = (a + 1) % 6
                    m.strip([ring[a], ring[a] + top - np.array([x, y, 0])], [ring[b], ring[b] + top - np.array([x, y, 0])], "trunk")
                for k in range(9):
                    l, r = plants.blade(rng, top, k * 0.7, rng.uniform(2.0, 3.0), 0.5, 10, 1.6, n=6)
                    m.strip(l, r, "palm")
            else:
                c = np.array([x, y, h * 0.6])
                for k in range(3):
                    cc = c + rng.normal(0, [0.6, 0.6, 0.4]); R = rng.uniform(1.2, 2.2)
                    ring = [cc + R * np.array([math.cos(a), math.sin(a), rng.uniform(-0.4, 0.2)]) for a in np.linspace(0, 6.28, 9, endpoint=False)]
                    m.fan(cc + np.array([0, 0, R * 0.9]), ring, "tree")
                    m.fan(cc - np.array([0, 0, R * 0.5]), ring, "tree_dark")
    m.save(path, os.path.basename(path), {"tree": (0.17, 0.33, 0.12), "tree_dark": (0.10, 0.22, 0.08),
                                         "palm": (0.25, 0.42, 0.13), "trunk": (0.35, 0.28, 0.20)})


def plant_model(name, mesh, x, y, yaw, scale, label, static, pose_z=MUD_Z):
    inert = "" if static else ("<inertial><mass>0.05</mass><inertia><ixx>1e-4</ixx><iyy>1e-4</iyy><izz>1e-4</izz>"
                               "<ixy>0</ixy><ixz>0</ixz><iyz>0</iyz></inertia></inertial><gravity>false</gravity>")
    return f"""<model name="{name}"><static>{str(static).lower()}</static><pose>{x:.4f} {y:.4f} {pose_z:.4f} 0 0 {yaw:.3f}</pose>
<link name="l">{inert}<visual name="v"><cast_shadows>false</cast_shadows><geometry><mesh><uri>model://paddy_plants/meshes/{mesh}.obj</uri><scale>{scale:.3f} {scale:.3f} {scale:.3f}</scale></mesh></geometry></visual></link>
<plugin filename="gz-sim-label-system" name="gz::sim::systems::Label"><label>{label}</label></plugin></model>"""


def box(name, pose, size, tex=None, color=(0.3, 0.25, 0.2), collide=False, transp=0.0, spec=0.05, tile=None):
    mat = (f"<material><ambient>{color[0]} {color[1]} {color[2]} 1</ambient><diffuse>{color[0]} {color[1]} {color[2]} 1</diffuse>"
           f"<specular>{spec} {spec} {spec} 1</specular>")
    if tex:
        mat += f"<pbr><metal><albedo_map>{tex}</albedo_map><roughness>0.9</roughness><metalness>0</metalness></metal></pbr>"
    mat += "</material>"
    col = f"<collision name='c'><geometry><box><size>{size[0]} {size[1]} {size[2]}</size></box></geometry></collision>" if collide else ""
    return (f"<model name='{name}'><static>true</static><pose>{pose}</pose><link name='l'>{col}<visual name='v'>"
            f"<cast_shadows>false</cast_shadows><transparency>{transp}</transparency>"
            f"<geometry><box><size>{size[0]} {size[1]} {size[2]}</size></box></geometry>{mat}</visual></link></model>")


def build(args):
    global FIELD, MUD
    if args.small:
        FIELD, MUD = SMALL_FIELD, SMALL_MUD
    if not os.path.exists(f"{PL}/variants.json") or args.remesh:
        build_meshes(); textures(); merged_trees(np.random.default_rng(5), f"{PL}/meshes/trees")
    V = json.load(open(f"{PL}/variants.json"))
    rng = np.random.default_rng(args.seed)
    rice, weeds, models = [], [], []
    rows_y = [(k + 0.5) * ROW_DY - FIELD["rows"] * ROW_DY / 2 for k in range(FIELD["rows"])]
    for ri, y in enumerate(rows_y):
        for k, x in enumerate(np.arange(FIELD["x0"] + 0.1, FIELD["x0"] + FIELD["length"], HILL_DX)):
            if rng.random() < 0.03:
                continue                                                  # missing hill
            xx, yy = x + rng.normal(0, 0.012), y + rng.normal(0, 0.010)
            var = f"rice_{rng.integers(N_VAR['rice']):02d}"; s = rng.uniform(0.9, 1.1); yaw = rng.uniform(0, 6.28)
            name = f"rice_{ri:02d}_{k:03d}"
            rice.append(dict(name=name, x=round(xx, 4), y=round(yy, 4), variant=var, scale=round(s, 3), yaw=round(yaw, 3),
                             h=round(V[var]["height"] * s, 3)))
            models.append(plant_model(name, var, xx, yy, yaw, s, LABEL["rice"], True))
    R = np.array([[r["x"], r["y"]] for r in rice])
    sp_names = list(plants.SPECIES); sp_p = [0.40, 0.35, 0.25]
    tries = 0
    while len(weeds) < args.weeds and tries < 20000:
        tries += 1
        x = rng.uniform(FIELD["x0"] + 0.05, FIELD["x0"] + FIELD["length"] - 0.05)
        if rng.random() < 0.3:                                            # intra-row: on a row line between hills
            y = rng.choice(rows_y) + rng.normal(0, 0.012)
        else:
            y = rng.uniform(rows_y[0] - 0.1, rows_y[-1] + 0.1)
        if np.min(np.hypot(R[:, 0] - x, R[:, 1] - y)) < 0.07:
            continue
        if weeds and min(math.hypot(w["x"] - x, w["y"] - y) for w in weeds) < 0.08:
            continue
        sp = sp_names[rng.choice(3, p=sp_p)]; var = f"{sp}_{rng.integers(N_VAR[sp]):02d}"
        s = rng.uniform(0.85, 1.15); yaw = rng.uniform(0, 6.28); name = f"weed_{len(weeds):03d}"
        weeds.append(dict(name=name, species=sp, x=round(x, 4), y=round(y, 4), variant=var, scale=round(s, 3), yaw=round(yaw, 3),
                          h=round(V[var]["height"] * s, 3)))
        models.append(plant_model(name, var, x, y, yaw, s, LABEL[sp], False))
    cx, cy = (MUD["x0"] + MUD["x1"]) / 2, (MUD["y0"] + MUD["y1"]) / 2; lx, ly = MUD["x1"] - MUD["x0"], MUD["y1"] - MUD["y0"]
    scen = [box("mud", f"{cx} {cy} {MUD_Z - 0.05} 0 0 0", (lx + 0.2, ly + 0.2, 0.1), "media/mud.png", (1, 1, 1)),
            box("water", f"{cx} {cy} {WATER_Z - 0.0005} 0 0 0", (lx, ly, 0.001), None, (0.36, 0.33, 0.24), transp=0.62, spec=0.6)]
    bw, bh = 0.45, 0.25                                                 # bunds (earth ridges)
    for nm, pose, size in (("bund_s", f"{cx} {MUD['y0'] - bw / 2} {bh / 2}", (lx + 2 * bw, bw, bh)),
                           ("bund_n", f"{cx} {MUD['y1'] + bw / 2} {bh / 2}", (lx + 2 * bw, bw, bh)),
                           ("bund_w", f"{MUD['x0'] - bw / 2} {cy} {bh / 2}", (bw, ly, bh)),
                           ("bund_e", f"{MUD['x1'] + bw / 2} {cy} {bh / 2}", (bw, ly, bh))):
        scen.append(box(nm, pose + " 0 0 0", size, "media/bund.png", (1, 1, 1), collide=True))
    for nm, y0 in (("far_s", MUD["y0"] - bw - 15), ("far_n", MUD["y1"] + bw + 15)):
        scen.append(box(nm, f"{cx} {y0} 0.02 0 0 0", (60, 30, 0.04), "media/rice_far.png", (1, 1, 1)))
    scen.append(box("far_e", f"{MUD['x1'] + bw + 15} {cy} 0.02 0 0 0", (30, ly + 2 * bw, 0.04), "media/rice_far.png", (1, 1, 1)))
    scen.append(box("far_w", f"{MUD['x0'] - bw - 15} {cy} 0.02 0 0 0", (30, ly + 2 * bw, 0.04), "media/rice_far.png", (1, 1, 1)))
    scen.append("<model name='trees'><static>true</static><link name='l'><visual name='v'><geometry><mesh>"
                "<uri>model://paddy_plants/meshes/trees.obj</uri></mesh></geometry></visual></link></model>")
    robot = "weeding_robot" if args.variant == "lugged" else "weeding_robot_smooth"
    if args.data:
        robot = "weeding_robot_data"
    sx, sy = args.start
    sun_el = math.radians(args.sun_elev); sun_az = math.radians(args.sun_az)
    sdir = (-math.cos(sun_el) * math.cos(sun_az), -math.cos(sun_el) * math.sin(sun_az), -math.sin(sun_el))
    system = "" if args.no_system else """<plugin filename="gz-sim-python-system-loader-system" name="gz::sim::systems::PythonSystemLoader">
<module_name>weeder_system</module_name></plugin>"""
    world = f"""<?xml version="1.0"?>
<!-- generated by worlds/build_world.py (seed {args.seed}): do not edit -->
<sdf version="1.9"><world name="paddy">
<physics name="1ms" type="dart"><max_step_size>0.001</max_step_size><real_time_factor>1.0</real_time_factor></physics>
<plugin filename="gz-sim-physics-system" name="gz::sim::systems::Physics"/>
<plugin filename="gz-sim-user-commands-system" name="gz::sim::systems::UserCommands"/>
<plugin filename="gz-sim-scene-broadcaster-system" name="gz::sim::systems::SceneBroadcaster"/>
<plugin filename="gz-sim-sensors-system" name="gz::sim::systems::Sensors"><render_engine>ogre2</render_engine></plugin>
{system}
<scene><ambient>0.55 0.55 0.55 1</ambient><background>0.62 0.75 0.90 1</background><shadows>true</shadows>
<sky><clouds>true</clouds></sky></scene>
<light type="directional" name="sun"><cast_shadows>true</cast_shadows><pose>0 0 20 0 0 0</pose>
<diffuse>1.0 0.97 0.90 1</diffuse><specular>0.4 0.4 0.4 1</specular><direction>{sdir[0]:.3f} {sdir[1]:.3f} {sdir[2]:.3f}</direction>
<intensity>{args.sun_int}</intensity></light>
<light type="directional" name="sky_fill"><cast_shadows>false</cast_shadows><pose>0 0 20 0 0 0</pose>
<diffuse>0.25 0.28 0.32 1</diffuse><specular>0 0 0 1</specular><direction>0.3 0.4 -0.8</direction></light>
<model name="hardpan"><static>true</static><link name="l"><collision name="c"><geometry><plane><normal>0 0 1</normal><size>200 200</size></plane></geometry>
<surface><friction><ode><mu>100</mu><mu2>100</mu2></ode></friction></surface></collision></link></model>
{chr(10).join(scen)}
{chr(10).join(models)}
<include><uri>model://{robot}</uri><name>robot</name><pose>{sx} {sy} 0.02 0 0 0</pose></include>
</world></sdf>
"""
    out = f"{HERE}/{args.name}.sdf"; open(out, "w").write(world)
    truth = dict(seed=args.seed, variant=args.variant, mud_z=MUD_Z, water_z=WATER_Z, rows_y=rows_y, row_dy=ROW_DY, hill_dx=HILL_DX,
                 field=FIELD, mud=MUD, start=[sx, sy], lanes=[-0.5, 0.0, 0.5] if args.small else [-1.0, -0.5, 0.0, 0.5, 1.0], rice=rice, weeds=weeds)
    json.dump(truth, open(f"{HERE}/{args.name}.json", "w"), indent=0)
    print(f"{out}: {len(rice)} rice hills, {len(weeds)} weeds, robot {robot} at ({sx}, {sy})")


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("--seed", type=int, default=1)
    ap.add_argument("--weeds", type=int, default=120)
    ap.add_argument("--name", default="paddy")
    ap.add_argument("--variant", default="lugged", choices=["lugged", "smooth"])
    ap.add_argument("--start", type=float, nargs=2, default=[-0.9, 0.0])
    ap.add_argument("--sun-elev", type=float, default=55.0)
    ap.add_argument("--sun-az", type=float, default=200.0)
    ap.add_argument("--sun-int", type=float, default=1.2)
    ap.add_argument("--data", action="store_true", help="robot with the extra segmentation camera (dataset capture)")
    ap.add_argument("--no-system", action="store_true", help="without the robot hardware system (viewing only)")
    ap.add_argument("--remesh", action="store_true")
    ap.add_argument("--small", action="store_true", help="small test plot (4 m x 1.5 m planted, 6 rows) instead of 8 m x 2.5 m")
    build(ap.parse_args())

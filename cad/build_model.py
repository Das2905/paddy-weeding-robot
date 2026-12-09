"""Build the Gazebo robot model from the CAD assembly cad/new_rice_weeding_robot.step.

The STEP file is only read. Parts are grouped into links at the pins of the CAD (yaw, shoulder, elbow, wrist, roll,
two fingers, four wheels); every link frame sits on its joint axis with the CAD orientation, so the zero pose of the
model is the CAD pose. Masses follow the rule of the engineering report (3D printed: 1.2 mm walls + 20 % infill PLA;
pins steel) and the parts not drawn in the CAD (gearmotors, servos, battery + electronics) are added as point masses
at the same places, so the total equals the report's 16.93 kg.

Output: models/weeding_robot/meshes/*.stl and models/weeding_robot/model_data.json (link frames, masses, inertias,
mesh list). models/build_sdf.py turns that into the SDF.

Needs cadquery (pip install cadquery); run once: python cad/build_model.py
"""
import json, os, struct
import numpy as np
import cadquery as cq
from OCP.STEPCAFControl import STEPCAFControl_Reader
from OCP.TDocStd import TDocStd_Document
from OCP.TCollection import TCollection_ExtendedString
from OCP.XCAFDoc import XCAFDoc_DocumentTool
from OCP.TDF import TDF_LabelSequence, TDF_Label
from OCP.TDataStd import TDataStd_Name
from OCP.TopLoc import TopLoc_Location
from OCP.TopAbs import TopAbs_SOLID
from OCP.TopExp import TopExp_Explorer
from OCP.GProp import GProp_GProps
from OCP.BRepGProp import BRepGProp

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
STEP = f"{ROOT}/cad/new_rice_weeding_robot.step"
OUT = f"{ROOT}/models/weeding_robot"
RHO_PLA, T_WALL, INFILL, RHO_ST = 1.24e-6, 1.2, 0.20, 7.85e-6        # kg/mm3, mm, -, kg/mm3


def read_parts(path):
    reader = STEPCAFControl_Reader(); reader.SetNameMode(True); reader.ReadFile(path)
    doc = TDocStd_Document(TCollection_ExtendedString("doc")); reader.Transfer(doc)
    st = XCAFDoc_DocumentTool.ShapeTool_s(doc.Main()); out = []

    def name(label):
        a = TDataStd_Name()
        return a.Get().ToExtString() if label.FindAttribute(TDataStd_Name.GetID_s(), a) else "?"

    def walk(label, loc):
        if st.IsAssembly_s(label):
            comps = TDF_LabelSequence(); st.GetComponents_s(label, comps)
            for i in range(1, comps.Length() + 1):
                c = comps.Value(i); ref = TDF_Label(); st.GetReferredShape_s(c, ref)
                walk(ref, loc * st.GetLocation_s(c))
        else:
            shp = st.GetShape_s(label).Moved(loc); exp = TopExp_Explorer(shp, TopAbs_SOLID)
            while exp.More():
                out.append((name(label), cq.Shape.cast(exp.Current()))); exp.Next()

    free = TDF_LabelSequence(); st.GetFreeShapes(free)
    for i in range(1, free.Length() + 1):
        walk(free.Value(i), TopLoc_Location())
    return out


def is_steel(n):
    return n.endswith("Pin") or n.startswith(("FingerPin", "AntennaRod"))


def part_mass(n, s):
    V, A = s.Volume(), s.Area()
    if is_steel(n):
        return RHO_ST * V
    if n == "Lens":
        return 2.5e-6 * V
    shell = min(V, A * T_WALL)
    return RHO_PLA * (shell + max(V - shell, 0) * INFILL)


def inertia(s, m):
    """inertia (kg m2) about the part's centre of mass, uniform density with the part mass; centre (mm)"""
    p = GProp_GProps(); BRepGProp.VolumeProperties_s(s.wrapped, p)
    M = p.MatrixOfInertia(); c = p.CentreOfMass()
    I = np.array([[M.Value(i, j) for j in (1, 2, 3)] for i in (1, 2, 3)]) * (m / p.Mass()) * 1e-6
    return I, np.array([c.X(), c.Y(), c.Z()])


# joint origins / axes taken from the pins of the CAD (mm)
JOINTS = {
    "yaw": dict(parent="base_link", child="turret", xyz=(240.0, 0.0, 311.3), axis=(0, 0, 1)),
    "shoulder": dict(parent="turret", child="upper_arm", xyz=(240.0, 0.0, 364.6), axis=(0, 1, 0)),
    "elbow": dict(parent="upper_arm", child="forearm", xyz=(439.7, 0.0, 429.5), axis=(0, 1, 0)),
    "wrist": dict(parent="forearm", child="wrist", xyz=(532.4, 0.0, 144.2), axis=(0, 1, 0)),
    "roll": dict(parent="wrist", child="palm", xyz=(541.5, 0.0, 79.8), axis=(0, 0, 1)),
    "finger_l": dict(parent="palm", child="finger_l", xyz=(548.3, 12.0, 31.3), axis=(1, 0, 0)),
    "finger_r": dict(parent="palm", child="finger_r", xyz=(548.3, -12.0, 31.3), axis=(1, 0, 0)),
}
WHEELS = {"wheel_fl": (260.0, 254.0), "wheel_fr": (260.0, -254.0), "wheel_rl": (-260.0, 254.0), "wheel_rr": (-260.0, -254.0)}
for w, (x, y) in WHEELS.items():
    JOINTS[w] = dict(parent="base_link", child=w, xyz=(x, y, 150.0), axis=(0, 1, 0))

# parts not drawn in the CAD: point masses (kg) at the place the report puts them
EXTRA = [("base_link", "drive gearmotor JGB37-520 x4", 0.20, [(260, 210, 175), (260, -210, 175), (-260, 210, 175), (-260, -210, 175)]),
         ("base_link", "yaw servo MG996R", 0.055, [(240, 0, 311.3)]),
         ("turret", "shoulder servo DS51150", 0.175, [(240, 0, 364.6)]),
         ("upper_arm", "elbow servo DS5180", 0.158, [(439.7, 0, 429.5)]),
         ("forearm", "wrist servo MG996R", 0.055, [(532.4, 0, 144.2)]),
         ("wrist", "roll servo MG996R", 0.055, [(541.5, 0, 79.8)]),
         ("base_link", "battery + electronics", 0.90, [(-120, 0, 334.9)])]
# the report's mass list has five servos (yaw, shoulder, elbow, wrist, roll); the small gripper servo is not in it

COLORS = {"chassis": (0.78, 0.80, 0.78), "tire": (0.10, 0.10, 0.10), "lug": (0.10, 0.10, 0.10), "hub": (0.95, 0.55, 0.10), "box": (0.13, 0.27, 0.45),
          "arm": (0.95, 0.55, 0.10), "steel": (0.70, 0.71, 0.73), "camera": (0.08, 0.08, 0.08), "lens": (0.25, 0.45, 0.70)}


def link_of(n, c):
    if n.startswith(("Tire", "Hub", "Lug")):
        return ("wheel_f" if c[0] > 0 else "wheel_r") + ("l" if c[1] > 0 else "r")
    if n in ("Turret_Rotor", "YawPin", "ShoulderPin"):
        return "turret"
    if n in ("Link1_UpperArm", "ElbowPin"):
        return "upper_arm"
    if n in ("Link2_Forearm", "WristPin"):
        return "forearm"
    if n in ("WristRoll_Prox", "RollPin"):
        return "wrist"
    if n in ("RollDistal_Palm", "FingerPin_L", "FingerPin_R"):
        return "palm"
    if n == "Finger_L":
        return "finger_l"
    if n == "Finger_R":
        return "finger_r"
    return "base_link"


def color_of(n):
    if n.startswith("Tire"):
        return "tire"
    if n.startswith("Lug"):
        return "lug"
    if n.startswith("Hub"):
        return "hub"
    if is_steel(n) or n.startswith("FingerPin"):
        return "steel"
    if n.startswith(("Enclosure", "Lid", "Fin_")):
        return "box"
    if n.startswith(("Turret", "Link", "Wrist", "Roll", "Finger", "BaseRing")):
        return "arm"
    if n.startswith(("CameraHousing", "CamBracket", "AntennaTip")):
        return "camera"
    if n == "Lens":
        return "lens"
    return "chassis"


# camera tilt (an ADDITION of this build, not in the CAD): the CAD housing points 28 deg up; the simulated camera looks
# down at the crop (pitch 0.815 rad, yaw -0.255 rad, models/build_sdf.py). Housing + lens turn about the lens centre,
# so the lens (= camera sensor position) stays where the CAD has it; the bracket follows the housing's pin upright and a
# mast extension carries it. Visual only: masses and inertias keep the CAD positions (0.1 kg moved ~7 cm, < 1 mm COM).
CAM_TILT_PARTS = ("CameraHousing", "Lens")
LENS_C = np.array([245.6, 130.0, 531.6])           # mm, CAD lens centre = camera sensor position
CAM_PIN = np.array([192.5, 130.0, 500.0])          # mm, CAD bracket pin (housing pivot)
MAST_TOP = np.array([180.0, 130.0, 490.0]); MAST_R = 18.0


def _Ry(a):
    c, s = np.cos(a), np.sin(a); return np.array([[c, 0, s], [0, 1, 0], [-s, 0, c]])


def _Rz(a):
    c, s = np.cos(a), np.sin(a); return np.array([[c, -s, 0], [s, c, 0], [0, 0, 1]])


CAM_R = _Rz(-0.255) @ _Ry(0.815) @ _Ry(-np.arctan2(21.6, 40.6)).T      # CAD axis (28 deg up) -> camera axis
PIN_NEW = LENS_C + CAM_R @ (CAM_PIN - LENS_C)


def camera_tilt(n, V):
    """V: (N, 3) mm in the CAD frame"""
    if n.startswith(CAM_TILT_PARTS):
        return LENS_C + (V - LENS_C) @ CAM_R.T
    if n.startswith("CamBracket"):
        return V + (PIN_NEW - CAM_PIN)
    return V


def mast_extension(n=24):
    """post from the CAD mast top to the moved bracket (triangles in mm)"""
    A = MAST_TOP - np.array([0, 0, 5.0]); B = PIN_NEW - np.array([0, 0, 12.0])
    ax = (B - A) / np.linalg.norm(B - A)
    u = np.cross(ax, [1.0, 0, 0]); u /= np.linalg.norm(u); w = np.cross(ax, u)
    ring = lambda C, a: C + MAST_R * (np.cos(a) * u + np.sin(a) * w)
    tris = []
    for i in range(n):
        a0, a1 = 2 * np.pi * i / n, 2 * np.pi * (i + 1) / n
        p0, p1, q0, q1 = ring(A, a0), ring(A, a1), ring(B, a0), ring(B, a1)
        tris += [(p0, p1, q1), (p0, q1, q0), (B, q0, q1), (A, p1, p0)]
    return tris


def write_stl(path, tris):
    with open(path, "wb") as f:
        f.write(b"\0" * 80); f.write(struct.pack("<I", len(tris)))
        for a, b, c in tris:
            nrm = np.cross(b - a, c - a); L = np.linalg.norm(nrm); nrm = nrm / L if L > 0 else nrm
            f.write(struct.pack("<12fH", *nrm, *a, *b, *c, 0))


def main():
    parts = read_parts(STEP)
    origin = {"base_link": np.zeros(3)}
    for j in JOINTS.values():
        origin[j["child"]] = np.array(j["xyz"])
    links = {k: dict(m=0.0, mc=np.zeros(3), items=[], meshes={}) for k in origin}
    for n, s in parts:
        c = np.array(s.Center().toTuple()); L = link_of(n, c); m = part_mass(n, s); I, cm = inertia(s, m)
        links[L]["items"].append((n, m, cm, I))
        verts, tris = s.tessellate(0.25, 0.25)
        V = (camera_tilt(n, np.array([v.toTuple() for v in verts])) - origin[L]) * 1e-3
        links[L]["meshes"].setdefault(color_of(n), []).extend([(V[a], V[b], V[c_]) for a, b, c_ in tris])
    links["base_link"]["meshes"].setdefault("chassis", []).extend([tuple(p * 1e-3 for p in t) for t in mast_extension()])
    for L, what, m, pts in EXTRA:
        for p in pts:
            links[L]["items"].append((what, m, np.array(p, float), np.zeros((3, 3))))
    os.makedirs(f"{OUT}/meshes", exist_ok=True)
    data = dict(source=os.path.basename(STEP), joints=JOINTS, links={}, colors=COLORS)
    total = 0.0
    for L, d in links.items():
        m = sum(it[1] for it in d["items"]); com = sum(it[1] * it[2] for it in d["items"]) / m
        I = np.zeros((3, 3))
        for _, mi, ci, Ii in d["items"]:
            r = (ci - com) * 1e-3
            I += Ii + mi * (np.dot(r, r) * np.eye(3) - np.outer(r, r))
        meshes = []
        for col, tris in d["meshes"].items():
            fn = f"{L}_{col}.stl"; write_stl(f"{OUT}/meshes/{fn}", tris); meshes.append(dict(file=fn, color=col))
        data["links"][L] = dict(origin_mm=origin[L].tolist(), mass=round(m, 4), com_mm=(com - origin[L]).round(2).tolist(),
                                inertia=I.round(11).tolist(), meshes=meshes, parts=sorted({it[0] for it in d["items"]}))
        total += m
    data["total_mass_kg"] = round(total, 3)
    json.dump(data, open(f"{OUT}/model_data.json", "w"), indent=1)
    print(f"{len(parts)} solids -> {len(links)} links, total mass {total:.2f} kg")
    for L, d in data["links"].items():
        print(f"  {L:10s} {d['mass']:7.3f} kg  com {d['com_mm']}")


if __name__ == "__main__":
    main()

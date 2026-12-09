"""Procedural plant meshes (OBJ + MTL, two-sided) for the paddy: transplanted rice hills and three weed types common
in rice: barnyard grass (Echinochloa crus-galli), a broadleaf (Monochoria-like heart-shaped leaves on long petioles)
and a sedge (Cyperus-like triangular stems with leaf whorl + brown flower heads).

Every mesh is a set of thin surfaces built from quads; both faces are written so ogre2 shows them from any side.
All dimensions in metres; z = 0 is the mud surface (the base of the plant).
"""
import math
import numpy as np


class Mesh:
    def __init__(self):
        self.v, self.f = [], {}           # f: material -> list of (i, j, k)

    def strip(self, left, right, mat):
        """two polylines of equal length -> quads between them (two-sided)"""
        n0 = len(self.v)
        for a, b in zip(left, right):
            self.v.append(a); self.v.append(b)
        F = self.f.setdefault(mat, [])
        for i in range(len(left) - 1):
            a, b, c, d = n0 + 2 * i, n0 + 2 * i + 1, n0 + 2 * i + 3, n0 + 2 * i + 2
            F += [(a, b, c), (a, c, d), (a, c, b), (a, d, c)]

    def fan(self, center, ring, mat):
        n0 = len(self.v); self.v.append(center); self.v.extend(ring)
        F = self.f.setdefault(mat, [])
        for i in range(len(ring)):
            a, b = n0 + 1 + i, n0 + 1 + (i + 1) % len(ring)
            F += [(n0, a, b), (n0, b, a)]

    def save(self, path, mtl_name, materials):
        """materials: name -> (r, g, b); writes path.obj + path.mtl with per-vertex normals per face"""
        V = np.array(self.v)
        with open(path + ".mtl", "w") as m:
            for k, (r, g, b) in materials.items():
                m.write(f"newmtl {k}\nKa {r:.3f} {g:.3f} {b:.3f}\nKd {r:.3f} {g:.3f} {b:.3f}\nKs 0.05 0.05 0.05\nNs 10\nd 1\nillum 2\n\n")
        with open(path + ".obj", "w") as o:
            o.write(f"mtllib {mtl_name}.mtl\n")
            for x, y, z in V:
                o.write(f"v {x:.4f} {y:.4f} {z:.4f}\n")
            vn = []
            for mat, F in self.f.items():
                for (i, j, k) in F:
                    n = np.cross(V[j] - V[i], V[k] - V[i]); L = np.linalg.norm(n)
                    vn.append(n / L if L > 0 else np.array([0, 0, 1.0]))
            for n in vn:
                o.write(f"vn {n[0]:.3f} {n[1]:.3f} {n[2]:.3f}\n")
            c = 1
            for mat, F in self.f.items():
                o.write(f"usemtl {mat}\n")
                for (i, j, k) in F:
                    o.write(f"f {i + 1}//{c} {j + 1}//{c} {k + 1}//{c}\n"); c += 1

    def points(self):
        return np.array(self.v)


def blade(rng, base, azim, length, width, lean, droop, twist=0.0, n=7):
    """grass blade: curved centreline leaving `base` at elevation angle (90-lean) and bending down (droop)"""
    t = np.linspace(0, 1, n)
    elev = math.radians(90 - lean) - droop * t ** 1.6
    ds = length / (n - 1)
    pts = [np.array(base, float)]
    d = np.array([math.cos(azim), math.sin(azim)])
    for i in range(1, n):
        e = elev[i - 1]
        pts.append(pts[-1] + ds * np.array([d[0] * math.cos(e), d[1] * math.cos(e), math.sin(e)]))
    side = np.array([-d[1], d[0], 0.0])
    w = width * (1 - 0.85 * t ** 1.3) * (0.6 + 0.4 * np.minimum(t * 4, 1))
    rot = [side * math.cos(twist * ti) + np.array([0, 0, 1.0]) * math.sin(twist * ti) * 0.3 for ti in t]
    left = [p - r * wi / 2 for p, r, wi in zip(pts, rot, w)]
    right = [p + r * wi / 2 for p, r, wi in zip(pts, rot, w)]
    return left, right


def rice_hill(rng):
    """3-5 transplanted seedlings, each with 4-6 tillers/leaves; 0.20-0.30 m high (2-4 weeks after transplanting)"""
    m = Mesh(); H = rng.uniform(0.20, 0.30)
    for s in range(rng.integers(3, 6)):
        bx, by = rng.normal(0, 0.012, 2)
        for k in range(rng.integers(4, 7)):
            L = H * rng.uniform(0.7, 1.1)
            mat = "rice_a" if rng.random() < 0.6 else "rice_b"
            l, r = blade(rng, (bx, by, -0.02), rng.uniform(0, 2 * math.pi), L, rng.uniform(0.007, 0.010),
                         rng.uniform(5, 28), rng.uniform(0.3, 1.1), rng.uniform(-0.5, 0.5))
            m.strip(l, r, mat)
        # pale sheath at the base
        l, r = blade(rng, (bx, by, -0.02), rng.uniform(0, 6.3), 0.06, 0.012, 2, 0.0)
        m.strip(l, r, "sheath")
    return m, H


def barnyard_grass(rng):
    """Echinochloa: lighter yellow-green, wider blades without ligule, more spreading/leaning, often reddish base"""
    m = Mesh(); H = rng.uniform(0.12, 0.30)
    for k in range(rng.integers(6, 12)):
        L = H * rng.uniform(0.6, 1.2)
        l, r = blade(rng, (rng.normal(0, 0.006), rng.normal(0, 0.006), -0.02), rng.uniform(0, 2 * math.pi), L,
                     rng.uniform(0.010, 0.016), rng.uniform(20, 50), rng.uniform(0.6, 1.4), rng.uniform(-0.8, 0.8))
        m.strip(l, r, "bg_a" if rng.random() < 0.65 else "bg_b")
    for k in range(3):
        l, r = blade(rng, (0, 0, -0.02), rng.uniform(0, 6.3), 0.05, 0.012, 10, 0.1)
        m.strip(l, r, "bg_base")
    return m, H


def broadleaf(rng):
    """Monochoria-like: 3-7 heart/ovate glossy leaves on long petioles, 0.08-0.20 m high"""
    m = Mesh(); H = rng.uniform(0.08, 0.20)
    for k in range(rng.integers(3, 8)):
        az = rng.uniform(0, 2 * math.pi); el = math.radians(rng.uniform(45, 80)); Lp = H * rng.uniform(0.6, 1.0)
        tip = np.array([math.cos(az) * math.cos(el) * Lp, math.sin(az) * math.cos(el) * Lp, math.sin(el) * Lp - 0.02])
        # petiole as a thin strip
        side = np.array([-math.sin(az), math.cos(az), 0]) * 0.0025
        line = [np.array([0, 0, -0.02]) + (tip - np.array([0, 0, -0.02])) * s for s in np.linspace(0, 1, 5)]
        m.strip([p - side for p in line], [p + side for p in line], "bl_stem")
        # leaf blade: heart-shaped outline, tilted outward
        Lb = rng.uniform(0.035, 0.07); Wb = Lb * rng.uniform(0.7, 0.95)
        tilt = math.radians(rng.uniform(10, 45))
        fwd = np.array([math.cos(az) * math.cos(tilt), math.sin(az) * math.cos(tilt), -math.sin(tilt)])
        lat = np.array([-math.sin(az), math.cos(az), 0.0])
        ring = []
        for th in np.linspace(0, 2 * math.pi, 18, endpoint=False):
            rr = (1 - math.sin(th) * 0.0) * (0.55 + 0.45 * math.cos(th)) ** 0.8
            u = math.cos(th) * 0.5 + 0.5; v = math.sin(th) * 0.5
            ring.append(tip + fwd * (u * Lb * rr - 0.008) + lat * (v * Wb * (1.0 if u > 0.1 else 0.6)))
        center = tip + fwd * Lb * 0.4 + np.array([0, 0, 0.004])
        m.fan(center, ring, "bl_a" if rng.random() < 0.6 else "bl_b")
    return m, H


def sedge(rng):
    """Cyperus-like: 2-5 erect triangular stems, short basal leaves, whorl of 3 leafy bracts + brown head at the top"""
    m = Mesh(); H = rng.uniform(0.12, 0.28)
    for k in range(rng.integers(5, 9)):
        l, r = blade(rng, (rng.normal(0, 0.004), rng.normal(0, 0.004), -0.02), rng.uniform(0, 6.3),
                     H * rng.uniform(0.3, 0.6), 0.005, rng.uniform(10, 35), rng.uniform(0.4, 1.0))
        m.strip(l, r, "sd_leaf")
    for s in range(rng.integers(2, 6)):
        lean = math.radians(rng.uniform(0, 15)); az = rng.uniform(0, 6.3); h = H * rng.uniform(0.8, 1.05)
        top = np.array([math.sin(lean) * math.cos(az) * h, math.sin(lean) * math.sin(az) * h, math.cos(lean) * h - 0.02])
        base = np.array([0, 0, -0.02]); side = np.array([-math.sin(az), math.cos(az), 0]) * 0.0022
        line = [base + (top - base) * t for t in np.linspace(0, 1, 6)]
        m.strip([p - side for p in line], [p + side for p in line], "sd_stem")
        for b in range(3):
            l, r = blade(rng, top, az + b * 2.1, rng.uniform(0.03, 0.07), 0.004, rng.uniform(40, 70), 0.6)
            m.strip(l, r, "sd_leaf")
        ring = [top + np.array([math.cos(a) * 0.012, math.sin(a) * 0.012, 0.004 + 0.004 * math.sin(3 * a)]) for a in np.linspace(0, 6.28, 8, endpoint=False)]
        m.fan(top + np.array([0, 0, 0.012]), ring, "sd_head")
    return m, H


MATERIALS = {"rice_a": (0.16, 0.42, 0.12), "rice_b": (0.20, 0.48, 0.14), "sheath": (0.55, 0.62, 0.40),
             "bg_a": (0.42, 0.58, 0.18), "bg_b": (0.50, 0.62, 0.22), "bg_base": (0.55, 0.25, 0.22),
             "bl_a": (0.10, 0.45, 0.20), "bl_b": (0.13, 0.52, 0.25), "bl_stem": (0.45, 0.55, 0.30),
             "sd_leaf": (0.30, 0.50, 0.15), "sd_stem": (0.38, 0.55, 0.20), "sd_head": (0.45, 0.30, 0.12)}
SPECIES = {"barnyard_grass": barnyard_grass, "broadleaf": broadleaf, "sedge": sedge}

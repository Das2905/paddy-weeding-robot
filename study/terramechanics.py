"""Wheel-soil model for the flooded paddy (Calc): the model and soil values of the engineering report (report 02,
weeding/weeding.py in the portfolio), so the simulation uses the same numbers.

Bekker pressure-sinkage + compaction resistance, Janosi-Hanamoto shear (traction vs slip) and, for the lugged wheel,
the lug term (soil sheared between the lugs, cut at the lug tips: lug height / lug width ratio hb). Soil: clayey
soil at 38 % moisture (Wong, Theory of Ground Vehicles): n 0.5, kc 13.19 kN/m^(n+1), kphi 692.15 kN/m^(n+2),
c 4.14 kPa, phi 13 deg, K 25 mm.

Gazebo has no soil, so the simulation gets the result of this model per wheel type:
  mu      = maximum traction / wheel load (Coulomb limit of the contact)
  slip_c  = initial slope of the Janosi curve as WheelSlip compliance: slip = slip_c * F / N
  roll_Nm = compaction resistance x effective radius (applied as a soil force at the wheel by the simulation)
Sideways the lugs do not bite (they run across the wheel): the lateral limit is the full shear strength of the
contact patch, (b l0 c + W tan phi) / W, and the lateral compliance follows from the same Janosi slope with the
patch length l0. This lateral part is an approximation of this project, not part of the report's model.
"""
import math
import numpy as np

SOIL = dict(n=0.5, kc=13.19e3, kphi=692.15e3, c=4.14e3, phi=math.radians(13.0), K=0.025)
WHEEL = dict(D=0.300, b=0.060)
LUGS = dict(h=0.030, w=0.0552, N=10)
MASS = 16.93                       # kg (report 02 / CAD)
G = 9.81
GRADE = 0.05                       # design grade of the report


def sinkage(W, D=WHEEL["D"], b=WHEEL["b"], s=SOIL):
    n = s["n"]
    return (3 * W / ((3 - n) * (s["kc"] + b * s["kphi"]) * math.sqrt(D))) ** (2 / (2 * n + 1))


def compaction_resistance(W, D=WHEEL["D"], b=WHEEL["b"], s=SOIL):
    n = s["n"]; e = (2 * n + 2) / (2 * n + 1)
    return (3 * W / math.sqrt(D)) ** e / ((3 - n) ** e * (n + 1) * (s["kc"] + b * s["kphi"]) ** (1 / (2 * n + 1)))


def _janosi(slip, l, K=SOIL["K"]):
    slip = np.maximum(np.asarray(slip, float), 1e-6)
    return 1 - K / (slip * l) * (1 - np.exp(-slip * l / K))


def wheel(W, lugged, s=SOIL):
    """traction model of one wheel under load W (N); returns dict with the curve and the sim parameters"""
    D, b = WHEEL["D"], WHEEL["b"]
    z0 = sinkage(W); l0 = math.sqrt((D / 2) ** 2 - (D / 2 - z0) ** 2)
    if lugged:
        h, w, N = LUGS["h"], LUGS["w"], LUGS["N"]
        pitch = math.pi * (D + 2 * h) / N; l = max(l0, pitch); hb = h / w
        Hmax = w * l * s["c"] * (1 + 2 * hb) + W * math.tan(s["phi"]) * (1 + 0.64 * hb * math.atan(1 / hb))
        r_eff = D / 2 + h / 2
    else:
        l = l0; Hmax = b * l * s["c"] + W * math.tan(s["phi"]); r_eff = D / 2
    slip = np.linspace(0.005, 0.6, 120)
    H = Hmax * _janosi(slip, l)
    Rc = compaction_resistance(W)
    mu = float(H[-1] / W)                                      # traction at 60 % slip = practical maximum
    slope = Hmax * l / (2 * s["K"])                            # dH/dslip at slip -> 0
    Hlat = b * l0 * s["c"] + W * math.tan(s["phi"])           # lateral: full shear of the patch, no lug help
    mu_lat = Hlat / W
    return dict(lugged=lugged, W=W, sinkage_m=z0, contact_m=l, Hmax=Hmax, slip=slip, H=H, R_c=Rc, r_eff=r_eff,
                mu=mu, slip_c=float(W / slope), roll_Nm=Rc * r_eff, mu_lat=mu_lat,
                slip_c_lat=float(W / (Hlat * l0 / (2 * s["K"]))))


def required_traction(mass=MASS, grade=GRADE):
    W = mass * G / 4
    return 4 * compaction_resistance(W) + mass * G * grade


def sim_params():
    W = MASS * G / 4
    out = {}
    for k, lug in (("lugged", True), ("smooth", False)):
        d = wheel(W, lug)
        out[k] = dict(mu=round(d["mu"], 3), slip_c=round(d["slip_c"], 3), roll_Nm=round(d["roll_Nm"], 3),
                      mu_lat=round(d["mu_lat"], 3), slip_c_lat=round(d["slip_c_lat"], 3),
                      r_eff=round(d["r_eff"], 4), W_N=round(W, 1))
    return out


if __name__ == "__main__":
    W = MASS * G / 4
    for lug in (False, True):
        d = wheel(W, lug)
        print(f"{'lugged' if lug else 'smooth':7s} sinkage {d['sinkage_m'] * 1e3:.1f} mm  contact {d['contact_m'] * 1e3:.1f} mm  "
              f"Hmax/wheel {d['Hmax']:.1f} N  H(60 %) {d['H'][-1]:.1f} N  mu {d['mu']:.3f}  R_c {d['R_c']:.2f} N  "
              f"slip_c {d['slip_c']:.3f}  roll {d['roll_Nm']:.3f} N m")
    print(f"required traction (rolling + {GRADE:.0%} grade): {required_traction():.1f} N for 4 wheels")
    print(sim_params())

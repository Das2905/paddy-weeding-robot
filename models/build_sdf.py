"""Write the robot SDF from models/weeding_robot/model_data.json (made from the CAD by cad/build_model.py).

Two variants for the traction study: weeding_robot (lugged wheels, as in the CAD) and weeding_robot_smooth (same
robot, smooth tyres: the lug meshes are left out). Wheel-soil parameters come from study/terramechanics.py.

Actuators (datasheet values of the engineering report):
  wheels    JGB37-520 12 V 1:168: stall 2.45 N m, no-load 25 rpm at the wheel
  yaw       MG996R (6 V)  1.08 N m, 0.14 s/60 deg      shoulder DS51150 (12 V) 16.19 N m, 0.17 s/60 deg
  elbow     DS5180 (7.4 V) 9.61 N m, 0.20 s/60 deg     wrist    MG996R (6 V)  1.08 N m, 0.14 s/60 deg
  roll, gripper: MG996R used as ordinary position servos
A DC motor gives T = T_stall * (duty - w / w0). The back-EMF part (T_stall / w0 * w) is the joint <damping>
(H-bridge in brake mode between PWM pulses), the duty part is applied by the hardware emulation (sim/hw_system.py).
The arm motors are the servos' own motor + gear train driven by an H-bridge, with an AS5600 magnetic encoder on each
pin (the firmware closes the loop); this is a design choice of this build, not of the original robot.
"""
import json, math, os, sys
HERE = os.path.dirname(os.path.abspath(__file__)); ROOT = os.path.dirname(HERE)
sys.path.insert(0, ROOT)
from study.terramechanics import sim_params

D = json.load(open(f"{HERE}/weeding_robot/model_data.json"))
rpm = lambda s60: (60 / 360) / s60 * 60
W0 = lambda n: n * 2 * math.pi / 60
ACT = {  # joint: (stall N m, no-load rad/s, lower, upper, gear friction N m)
    "yaw": (1.08, W0(rpm(0.14)), -2.9, 2.9, 0.02),
    "shoulder": (16.19, W0(rpm(0.17)), -1.7, 1.2, 0.10),
    "elbow": (9.61, W0(rpm(0.20)), -2.6, 1.7, 0.06),
    "wrist": (1.08, W0(rpm(0.14)), -2.2, 2.2, 0.02),
    "roll": (1.08, W0(rpm(0.14)), -3.1, 3.1, 0.02),
    "finger_l": (1.08, W0(rpm(0.14)), -0.15, 0.7, 0.01),
    "finger_r": (1.08, W0(rpm(0.14)), -0.7, 0.15, 0.01),
}
WHEEL_STALL, WHEEL_W0 = 2.45, W0(25.0)
ROTOR_REFLECTED = 0.014        # kg m2: 520-size motor rotor ~5e-7 kg m2 x 168^2 (assumed), added to the wheel spin axis
COL = D["colors"]


def f(v, n=6):
    return " ".join(f"{x:.{n}g}" for x in v)


def mm(v):
    return [x * 1e-3 for x in v]


def inertial(L, extra_iyy=0.0):
    # extra_iyy (reflected rotor inertia on the spin axis) also goes half to ixx/izz: keeps the tensor physical
    # (triangle inequality); the effect on the chassis is negligible
    d = D["links"][L]; I = d["inertia"]
    return (f"<inertial><pose>{f(mm(d['com_mm']))} 0 0 0</pose><mass>{d['mass']:.5f}</mass><inertia>"
            f"<ixx>{max(I[0][0] + extra_iyy / 2, 1e-9):.7g}</ixx><ixy>{I[0][1]:.7g}</ixy><ixz>{I[0][2]:.7g}</ixz>"
            f"<iyy>{max(I[1][1] + extra_iyy, 1e-9):.7g}</iyy><iyz>{I[1][2]:.7g}</iyz><izz>{max(I[2][2] + extra_iyy / 2, 1e-9):.7g}</izz></inertia></inertial>")


def visuals(L, skip=()):
    out = []
    for m in D["links"][L]["meshes"]:
        if m["color"] in skip:
            continue
        r, g, b = COL[m["color"]]
        metal = 0.8 if m["color"] == "steel" else 0.0
        rough = 0.35 if m["color"] in ("steel", "lens") else 0.7
        out.append(f"""<visual name="v_{m['color']}"><geometry><mesh><uri>model://weeding_robot/meshes/{m['file']}</uri></mesh></geometry>
<material><ambient>{r} {g} {b} 1</ambient><diffuse>{r} {g} {b} 1</diffuse><specular>0.2 0.2 0.2 1</specular>
<pbr><metal><metalness>{metal}</metalness><roughness>{rough}</roughness></metal></pbr></material></visual>""")
    return "\n".join(out)


def pose_of(L, parent):
    o = D["links"][L]["origin_mm"]
    return f"<pose relative_to='{parent}'>{f(mm(o))} 0 0 0</pose>" if parent == "__model__" else ""


# weed basket on the platform (front right): an ADDITION of this build, not in the CAD; visual only, 0.15 kg not counted
_bk = [("bk_floor", (0.09, -0.14, 0.283), (0.16, 0.13, 0.006)), ("bk_front", (0.168, -0.14, 0.34), (0.004, 0.13, 0.12)),
       ("bk_back", (0.012, -0.14, 0.34), (0.004, 0.13, 0.12)), ("bk_left", (0.09, -0.077, 0.34), (0.16, 0.004, 0.12)),
       ("bk_right", (0.09, -0.203, 0.34), (0.16, 0.004, 0.12))]
BASKET = "\n".join(f"""<visual name="{n}"><pose>{p[0]} {p[1]} {p[2]} 0 0 0</pose><geometry><box><size>{s[0]} {s[1]} {s[2]}</size></box></geometry>
<material><ambient>0.20 0.45 0.25 1</ambient><diffuse>0.20 0.45 0.25 1</diffuse></material></visual>""" for n, p, s in _bk)


SEG_CAMERA = """<sensor name="seg" type="segmentation">
  <pose>0.2456 0.13 0.5316 0 0.815 -0.255</pose>
  <always_on>1</always_on><update_rate>10</update_rate><topic>weeder/seg</topic>
  <camera name="seg"><segmentation_type>semantic</segmentation_type><horizontal_fov>1.15</horizontal_fov>
    <image><width>640</width><height>480</height></image><clip><near>0.05</near><far>60</far></clip></camera>
</sensor>"""


def build(variant, data=False):
    """data=True: the lugged robot plus a semantic segmentation camera at the camera pose (dataset labelling only)"""
    lugged = variant == "lugged"
    tp = sim_params()[variant]
    links, joints = [], []
    links.append(f"""<link name="base_link">{inertial('base_link')}
{visuals('base_link')}
{BASKET}
<collision name="platform"><pose>0 0 0.26 0 0 0</pose><geometry><box><size>0.6 0.42 0.04</size></box></geometry></collision>
<collision name="enclosure"><pose>-0.12 0 0.34 0 0 0</pose><geometry><box><size>0.24 0.18 0.12</size></box></geometry></collision>
<sensor name="camera" type="camera">
  <pose>0.2456 0.13 0.5316 0 0.815 -0.255</pose>
  <always_on>1</always_on><update_rate>10</update_rate><visualize>false</visualize><topic>weeder/camera</topic>
  <camera name="cam"><horizontal_fov>1.15</horizontal_fov>
    <image><width>640</width><height>480</height><format>R8G8B8</format></image>
    <clip><near>0.05</near><far>60</far></clip>
    <noise><type>gaussian</type><mean>0</mean><stddev>0.007</stddev></noise></camera>
</sensor>
{SEG_CAMERA if data else ""}
</link>""")
    for L in ("turret", "upper_arm", "forearm", "wrist", "palm", "finger_l", "finger_r"):
        o = D["links"][L]["origin_mm"]
        links.append(f"""<link name="{L}"><pose>{f(mm(o))} 0 0 0</pose>{inertial(L)}
{visuals(L)}</link>""")
    for w in ("wheel_fl", "wheel_fr", "wheel_rl", "wheel_rr"):
        o = D["links"][w]["origin_mm"]
        links.append(f"""<link name="{w}"><pose>{f(mm(o))} 0 0 0</pose>{inertial(w, ROTOR_REFLECTED)}
{visuals(w, skip=() if lugged else ("lug",))}
<collision name="tyre"><pose>0 0 0 1.5707963 0 0</pose><geometry><cylinder><radius>{tp['r_eff']}</radius><length>0.06</length></cylinder></geometry>
<surface><friction><ode><mu>{tp['mu_lat']}</mu><mu2>{tp['mu']}</mu2><fdir1>0 0 1</fdir1><slip1>0</slip1><slip2>0</slip2></ode></friction>
<contact><ode><kp>1e6</kp><kd>100</kd></ode></contact></surface></collision></link>""")
    for j, d in D["joints"].items():
        if j.startswith("wheel"):
            lim = f"<limit><lower>-1e16</lower><upper>1e16</upper><effort>{WHEEL_STALL}</effort><velocity>{WHEEL_W0 * 1.5:.3f}</velocity></limit>"
            dyn = f"<dynamics><damping>{WHEEL_STALL / WHEEL_W0:.4f}</damping><friction>0.05</friction></dynamics>"
        else:
            Ts, w0, lo, hi, fr = ACT[j]
            lim = f"<limit><lower>{lo}</lower><upper>{hi}</upper><effort>{Ts}</effort><velocity>{w0 * 1.5:.3f}</velocity></limit>"
            dyn = f"<dynamics><damping>{Ts / w0:.4f}</damping><friction>{fr}</friction></dynamics>"
        joints.append(f"""<joint name="{j}_joint" type="revolute"><parent>{d['parent']}</parent><child>{d['child']}</child>
<axis><xyz>{f(d['axis'])}</xyz>{lim}{dyn}</axis></joint>""")
    slip = "\n".join(f"""<wheel link_name="{w}"><slip_compliance_lateral>{tp['slip_c_lat']}</slip_compliance_lateral>
<slip_compliance_longitudinal>{tp['slip_c']}</slip_compliance_longitudinal><wheel_normal_force>{tp['W_N']}</wheel_normal_force>
<wheel_radius>{tp['r_eff']}</wheel_radius></wheel>""" for w in ("wheel_fl", "wheel_fr", "wheel_rl", "wheel_rr"))
    name = ("weeding_robot" if lugged else "weeding_robot_smooth") + ("_data" if data else "")
    sdf = f"""<?xml version="1.0"?>
<!-- generated by models/build_sdf.py from the CAD (cad/new_rice_weeding_robot.step): do not edit -->
<sdf version="1.9"><model name="{name}">
<self_collide>false</self_collide>
{chr(10).join(links)}
{chr(10).join(joints)}
<plugin filename="gz-sim-wheel-slip-system" name="gz::sim::systems::WheelSlip">
{slip}
</plugin>
</model></sdf>
"""
    os.makedirs(f"{HERE}/{name}", exist_ok=True)
    open(f"{HERE}/{name}/model.sdf", "w").write(sdf)
    open(f"{HERE}/{name}/model.config", "w").write(f"""<?xml version="1.0"?>
<model><name>{name}</name><version>1.0</version><sdf version="1.9">model.sdf</sdf>
<description>Paddy weeding robot from the CAD new_rice_weeding_robot.step ({variant} wheels)</description></model>
""")
    print(f"wrote models/{name}/model.sdf  (wheels: {variant}, mu {tp['mu']} / lateral {tp['mu_lat']}, slip_c {tp['slip_c']} / {tp['slip_c_lat']})")


if __name__ == "__main__":
    build("lugged"); build("smooth"); build("lugged", data=True)

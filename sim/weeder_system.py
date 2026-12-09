"""Gazebo system (Python, loaded by the world) that stands in for the robot's electronics and for the paddy soil.

Every 10 ms of simulated time it sends a sensor packet (encoders, AS5600s, IMU, battery) over UDP to the firmware
(firmware/sitl) and waits for the actuator packet (PWM duties, servo pulses): lockstep, so the firmware runs on
simulated time and the result does not depend on the speed of the computer. If no firmware answers, the simulation
keeps running with the motors off and re-locks when the firmware starts.

Every 1 ms physics step it applies the motor torques, the servo loops, the soil resistance at the wheels and the
pull-out resistance of a gripped weed, and it decides grasps (gripper closing around a weed stem), releases
(into the basket or back onto the mud) and rice damage (grasp next to a hill, wheel over a hill).

Environment: WEEDER_TRUTH (world truth json, default worlds/paddy.json), WEEDER_LOG (jsonl log, optional),
WEEDER_FW_PORT (9100), WEEDER_SIM_PORT (9101), WEEDER_VARIANT (lugged|smooth, for the soil resistance).
"""
import json, math, os, socket, sys, time
import numpy as np
HERE = os.path.dirname(os.path.abspath(__file__)); ROOT = os.path.dirname(HERE)
sys.path.insert(0, ROOT)
from gz.sim8 import World, Model, Link, Joint
from gz.math7 import Vector3d, Pose3d, Quaterniond
from gz.transport13 import Node
from gz.msgs10.stringmsg_pb2 import StringMsg
from sim import hardware as hw
from sim import armkin
from study.terramechanics import sim_params

BASKET = dict(x=(0.01, 0.17), y=(-0.205, -0.075), z_top=0.40)     # robot frame (m); see models/build_sdf.py
BASKET_FLOOR_Z = 0.287                                               # top of the basket floor (robot frame)


def _q(rot):
    return np.array([rot.w(), rot.x(), rot.y(), rot.z()])


def _rotate(q, v):
    w, x, y, z = q
    R = np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - w * z), 2 * (x * z + w * y)],
                  [2 * (x * y + w * z), 1 - 2 * (x * x + z * z), 2 * (y * z - w * x)],
                  [2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y)]])
    return R @ np.asarray(v, float), R


class WeederSystem:
    def configure(self, entity, sdf, ecm, event_mgr):
        # a world system is configured before the models exist: entities are looked up on the first update
        self.world = World(entity); self.ready = False

    def _setup(self, ecm):
        self.robot = Model(self.world.model_by_name(ecm, "robot"))
        if not self.robot.valid(ecm):
            return False
        J = lambda n: Joint(self.robot.joint_by_name(ecm, f"{n}_joint"))
        self.wheel_j = [J(f"wheel_{w}") for w in hw.WHEELS]
        self.arm_j = [J(n) for n in hw.ARM_JOINTS]
        self.roll_j, self.fl_j, self.fr_j = J("roll"), J("finger_l"), J("finger_r")
        for j in self.wheel_j + self.arm_j + [self.roll_j, self.fl_j, self.fr_j]:
            j.enable_position_check(ecm); j.enable_velocity_check(ecm)
        L = lambda n: Link(self.robot.link_by_name(ecm, n))
        self.base = L("base_link"); self.palm = L("palm"); self.wheel_l = [L(f"wheel_{w}") for w in hw.WHEELS]
        self.base.enable_velocity_checks(ecm); self.base.enable_acceleration_checks(ecm)
        for l in self.wheel_l:
            l.enable_velocity_checks(ecm)
        self.truth = json.load(open(os.environ.get("WEEDER_TRUTH", f"{ROOT}/worlds/paddy.json")))
        variant = os.environ.get("WEEDER_VARIANT", self.truth.get("variant", "lugged"))
        tp = sim_params()[variant]; self.R_c = tp["roll_Nm"] / tp["r_eff"]
        self.rng = np.random.default_rng(int(self.truth.get("seed", 0)) + 99)
        self.weeds = {}
        for w in self.truth["weeds"]:
            ent = self.world.model_by_name(ecm, w["name"])
            if ent:
                self.weeds[w["name"]] = dict(model=Model(ent), info=w, state="rooted", root=hw.WeedRoot(w["species"], self.rng),
                                            xy=np.array([w["x"], w["y"]]), yaw=w["yaw"])
        self.rice = np.array([[r["x"], r["y"]] for r in self.truth["rice"]])
        self.rice_hit = set()
        self.held = None; self.grip_closed = True          # fingers start at the closed CAD pose
        # firmware link
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.sock.bind(("127.0.0.1", int(os.environ.get("WEEDER_SIM_PORT", "9101"))))
        self.fw_addr = ("127.0.0.1", int(os.environ.get("WEEDER_FW_PORT", "9100")))
        self.connected = False; self.seq = 0; self.act = None; self.last_ok = -1.0; self.timeouts = 0
        self.duty_w = [0.0] * 4; self.duty_a = [0.0] * 4; self.roll_us = 1500; self.grip_us = hw.GRIP_US_OPEN
        self.next_basket = 0.0; self.basket_rng = np.random.default_rng(5)
        self.next_ctrl = 0.0; self.battery = hw.Battery(); self.power = hw.P_IDLE; self.vbat = 12.6; self.soc = 1.0
        self.energy_j = 0.0
        log = os.environ.get("WEEDER_LOG"); self.log = open(log, "a") if log else None; self.next_log = 0.0
        self.node = Node(); self.pub = self.node.advertise("weeder/state", StringMsg); self.next_pub = 0.0
        self.events = []
        self.capture = None
        if os.environ.get("WEEDER_CAPTURE"):
            self._plan_capture(); self.cap_i = -1; self.cap_next = 1.0
        print(f"[weeder_system] {len(self.weeds)} weeds, {len(self.rice)} rice hills, soil R_c {self.R_c:.2f} N/wheel ({variant})"
              + (f", CAPTURE {len(self.capture)} poses" if self.capture else ""), flush=True)
        self.ready = True
        return True

    # ------------------------------------------------------------------------------------------------ dataset capture
    def _plan_capture(self):
        """robot poses along every lane (teleported, no firmware) with jitter; arm parked or in view"""
        rng = np.random.default_rng(int(self.truth.get("seed", 0)) + 7); T = self.truth; poses = []
        step = float(os.environ.get("WEEDER_CAPTURE_STEP", "0.30"))
        x_end = T["field"]["x0"] + T["field"]["length"] - 0.5
        for lane in T["lanes"]:
            x = T["field"]["x0"] - 1.4 + rng.uniform(0, step)
            while x < x_end:
                arm = armkin.CARRY
                if rng.random() < 0.3:
                    for _ in range(20):
                        q = armkin.inverse(rng.uniform(0.40, 0.64), rng.uniform(-0.2, 0.2), rng.uniform(0.0, 0.30))
                        if q:
                            arm = q; break
                poses.append(dict(x=x, y=lane + rng.normal(0, 0.04), yaw=rng.normal(0, 0.06), arm=list(arm),
                                  grip=float(rng.choice([hw.GRIP_OPEN, hw.GRIP_CLOSED]))))
                x += step * rng.uniform(0.7, 1.3)
        self.capture = poses

    def _capture_step(self, t, ecm):
        if t >= self.cap_next and self.cap_i + 1 < len(self.capture):
            self.cap_i += 1; self.cap_next = t + float(os.environ.get("WEEDER_CAPTURE_HOLD", "0.6"))
            p = self.capture[self.cap_i]
            self.robot.set_world_pose_cmd(ecm, Pose3d(p["x"], p["y"], 0.016, 0, 0, p["yaw"]))
            self.cap_set_t = t
        if self.cap_i < 0:
            return
        p = self.capture[self.cap_i]
        for j, q in zip(self.arm_j, p["arm"]):
            j.reset_position(ecm, [q]); j.reset_velocity(ecm, [0.0])
        self.fl_j.reset_position(ecm, [p["grip"]]); self.fr_j.reset_position(ecm, [-p["grip"]])
        for j in self.wheel_j:
            j.set_force(ecm, [0.0])

    # ------------------------------------------------------------------------------------------------ helpers
    def _event(self, t, kind, **kw):
        e = dict(t=round(t, 3), event=kind, **kw); self.events.append(e)
        if self.log:
            self.log.write(json.dumps(e) + "\n"); self.log.flush()

    def _base_pose(self, ecm):
        p = self.base.world_pose(ecm); pos = p.pos(); q = _q(p.rot())
        return np.array([pos.x(), pos.y(), pos.z()]), q

    def _grasp_world(self, ecm):
        p = self.palm.world_pose(ecm); pos = p.pos(); q = _q(p.rot())
        v, _ = _rotate(q, hw.GRASP_POINT)
        return np.array([pos.x(), pos.y(), pos.z()]) + v

    def _jp(self, j, ecm):
        v = j.position(ecm); return v[0] if v else 0.0

    def _jv(self, j, ecm):
        v = j.velocity(ecm); return v[0] if v else 0.0

    # ------------------------------------------------------------------------------------------------ firmware link
    def _exchange(self, t, ecm):
        enc = [hw.encoder_count(self._jp(j, ecm)) for j in self.wheel_j]
        raw = [hw.as5600_raw(n, self._jp(j, ecm), self.rng) for n, j in zip(hw.ARM_JOINTS, self.arm_j)]
        pos, q = self._base_pose(ecm)
        acc_w = self.base.world_linear_acceleration(ecm); gyro_w = self.base.world_angular_velocity(ecm)
        _, R = _rotate(q, [0, 0, 0])
        a = np.array([acc_w.x(), acc_w.y(), acc_w.z()]) if acc_w else np.zeros(3)
        g = np.array([gyro_w.x(), gyro_w.y(), gyro_w.z()]) if gyro_w else np.zeros(3)
        acc_b = R.T @ (a + np.array([0, 0, 9.81])) + self.rng.normal(0, 0.05, 3)
        gyro_b = R.T @ g + self.rng.normal(0, 0.002, 3)
        self.seq += 1
        pkt = hw.pack_sensors(self.seq, t, enc, raw, acc_b, gyro_b, self.vbat)
        try:
            self.sock.sendto(pkt, self.fw_addr)
        except OSError:
            pass
        self.sock.settimeout(1.0 if self.connected else 0.0)
        act = None; alive = False
        try:
            while True:
                buf, _ = self.sock.recvfrom(256)
                a_ = hw.unpack_actuators(buf)
                if a_ and a_["seq"] == self.seq:
                    act = a_; break
                alive = alive or bool(a_)               # a late reply to an earlier packet: the firmware is there
                self.sock.settimeout(1.0 if self.connected else 0.0)
        except (BlockingIOError, socket.timeout):
            pass
        if act:
            if not self.connected:
                print(f"[weeder_system] firmware connected at t={t:.2f} s", flush=True)
            self.connected = True; self.last_ok = t
            self.duty_w, self.duty_a = act["wheel"], act["arm"]; self.roll_us, self.grip_us = act["roll_us"], act["grip_us"]
        elif self.connected:
            self.timeouts += 1
            print(f"[weeder_system] firmware silent at t={t:.2f} s: motors off until it answers", flush=True)
            self.connected = False
            self.duty_w = [0.0] * 4; self.duty_a = [0.0] * 4
        elif alive:   # switch to lockstep: from the next step on, wait for replies
            print(f"[weeder_system] firmware answering (late) at t={t:.2f} s, switching to lockstep", flush=True)
            self.connected = True; self.last_ok = t

    # ------------------------------------------------------------------------------------------------ per step
    def pre_update(self, info, ecm):
        if not self.ready and not self._setup(ecm):
            return
        if info.paused:
            return
        t = info.sim_time.total_seconds(); dt = info.dt.total_seconds() if info.dt.total_seconds() > 0 else 0.001
        if self.capture:
            self._capture_step(t, ecm)
            return
        if t + 1e-9 >= self.next_ctrl:
            self.next_ctrl = t + hw.CONTROL_DT
            self._exchange(t, ecm)
        P = hw.P_IDLE
        # wheels: H-bridge duty -> torque; soil compaction resistance at each wheel along the heading
        pos, q = self._base_pose(ecm); heading, _ = _rotate(q, [1, 0, 0])
        for j, l, d in zip(self.wheel_j, self.wheel_l, self.duty_w):
            T = hw.WHEEL_STALL * max(-1.0, min(1.0, d)); j.set_force(ecm, [T])
            P += hw.V_SUPPLY["wheel"] * hw.motor_current("wheel", T, hw.WHEEL_STALL)
            v = l.world_linear_velocity(ecm)
            vl = (v.x() * heading[0] + v.y() * heading[1]) if v else 0.0
            F = hw.soil_resistance(vl, self.R_c)
            l.add_world_force(ecm, Vector3d(F * heading[0], F * heading[1], 0.0))
        for n, j, d in zip(hw.ARM_JOINTS, self.arm_j, self.duty_a):
            T = hw.ARM_STALL[n] * max(-1.0, min(1.0, d)); j.set_force(ecm, [T])
            P += hw.V_SUPPLY[n] * hw.motor_current(n, T, hw.ARM_STALL[n])
        # servos (internal loops)
        tr = hw.servo_angle_from_us(self.roll_us, *hw.ROLL_US)
        T = hw.servo_torque(tr, self._jp(self.roll_j, ecm), self._jv(self.roll_j, ecm)); self.roll_j.set_force(ecm, [T])
        P += hw.V_SUPPLY["servo"] * hw.motor_current("servo", T, hw.SERVO_STALL)
        tg = hw.grip_target(self.grip_us)
        fl, fr = self._jp(self.fl_j, ecm), self._jp(self.fr_j, ecm)
        T1 = hw.servo_torque(tg, fl, self._jv(self.fl_j, ecm), kp=20.0); self.fl_j.set_force(ecm, [T1])
        T2 = hw.servo_torque(-tg, fr, self._jv(self.fr_j, ecm), kp=20.0); self.fr_j.set_force(ecm, [T2])
        P += hw.V_SUPPLY["servo"] * hw.motor_current("servo", max(abs(T1), abs(T2)), hw.SERVO_STALL)
        self.power = P; self.energy_j += P * dt
        self.vbat, self.soc = self.battery.step(P, dt)
        # gripper / weeds
        closed = fl < 0.12 and fr > -0.12; opened = fl > 0.35 and fr < -0.35
        g = self._grasp_world(ecm)
        if closed and not self.grip_closed:
            self._on_close(t, g, pos, q)
        if opened and self.grip_closed:
            self._on_open(t, g, pos, q, ecm)
        if closed:
            self.grip_closed = True
        elif opened:
            self.grip_closed = False
        if self.held:
            w = self.weeds[self.held]
            Fz = w["root"].force(g[2])
            if w["state"] == "gripped" and w["root"].free:
                w["state"] = "uprooted"; self._event(t, "uprooted", weed=self.held, species=w["info"]["species"], F_peak=round(w["root"].F, 2))
            if Fz:
                self.palm.add_world_force(ecm, Vector3d(0, 0, Fz))
            if w["state"] == "uprooted":
                w["model"].set_world_pose_cmd(ecm, Pose3d(g[0], g[1], g[2] - 0.03, 0, 0, w["yaw"]))
        if t >= self.next_basket:                                         # collected weeds ride in the basket (50 Hz)
            self.next_basket = t + 0.02
            for w in self.weeds.values():
                if w["state"] == "collected":
                    self._place_in_basket(w, pos, q, ecm)
        # wheels over rice hills (every 10 ms)
        if abs(t - round(t, 2)) < 1e-6 and len(self.rice):
            for l in self.wheel_l:
                p = l.world_pose(ecm).pos(); d = self.rice - np.array([p.x(), p.y()])
                along = d @ heading[:2]; lat = d @ np.array([-heading[1], heading[0]])
                for i in np.where((np.abs(along) < 0.07) & (np.abs(lat) < 0.045))[0]:
                    if i not in self.rice_hit:
                        self.rice_hit.add(i); self._event(t, "rice_crushed", rice=self.truth["rice"][i]["name"])

    def _basket_slot(self):
        """a resting pose for a collected weed in the basket (robot frame): stem base on the floor, leaning along x"""
        r = self.basket_rng
        x = r.uniform(BASKET["x"][0] + 0.03, BASKET["x"][1] - 0.03); y = r.uniform(BASKET["y"][0] + 0.025, BASKET["y"][1] - 0.025)
        lean = r.uniform(0.7, 1.1) * (1 if x < sum(BASKET["x"]) / 2 else -1)   # lean towards the far wall, over the pile
        roll, yaw = r.uniform(-0.25, 0.25), r.uniform(-3.14, 3.14)
        cr, sr, cp, sp = math.cos(roll / 2), math.sin(roll / 2), math.cos(lean / 2), math.sin(lean / 2)
        cy, sy = math.cos(yaw / 2), math.sin(yaw / 2)
        ql = (cr * cp * cy + sr * sp * sy, sr * cp * cy - cr * sp * sy, cr * sp * cy + sr * cp * sy, cr * cp * sy - sr * sp * cy)
        return np.array([x, y, BASKET_FLOOR_Z]), np.array(ql)

    def _place_in_basket(self, w, pos, q, ecm):
        off, ql = w["slot"]
        p = pos + _rotate(q, off)[0]
        a, b = q, ql                                                      # world orientation = robot * local
        qw = (a[0] * b[0] - a[1] * b[1] - a[2] * b[2] - a[3] * b[3], a[0] * b[1] + a[1] * b[0] + a[2] * b[3] - a[3] * b[2],
              a[0] * b[2] - a[1] * b[3] + a[2] * b[0] + a[3] * b[1], a[0] * b[3] + a[1] * b[2] - a[2] * b[1] + a[3] * b[0])
        w["model"].set_world_pose_cmd(ecm, Pose3d(p[0], p[1], p[2], *qw))

    def _to_robot(self, p, pos, q):
        _, R = _rotate(q, [0, 0, 0]); return R.T @ (np.asarray(p) - pos)

    def _on_close(self, t, g, pos, q):
        mud = self.truth["mud_z"]
        if g[2] > mud + 0.07:
            return
        best, bd = None, hw.CAPTURE_R
        for n, w in self.weeds.items():
            if w["state"] != "rooted":
                continue
            d = float(np.hypot(*(w["xy"] - g[:2])))
            if d < bd:
                best, bd = n, d
        for i in np.where(np.hypot(*(self.rice - g[:2]).T) < hw.RICE_HIT_R)[0]:
            if i not in self.rice_hit:
                self.rice_hit.add(i); self._event(t, "rice_gripped", rice=self.truth["rice"][i]["name"])
        if best:
            self.held = best; w = self.weeds[best]; w["state"] = "gripped"; w["root"].z0 = None
            self._event(t, "grasp", weed=best, species=w["info"]["species"], miss_mm=round(bd * 1e3, 1))
        else:
            self._event(t, "grasp_empty", x=round(g[0], 3), y=round(g[1], 3))

    def _on_open(self, t, g, pos, q, ecm):
        if not self.held:
            return
        w = self.weeds[self.held]; r = self._to_robot(g, pos, q)
        if w["state"] == "uprooted":
            if BASKET["x"][0] - 0.03 < r[0] < BASKET["x"][1] + 0.03 and BASKET["y"][0] - 0.03 < r[1] < BASKET["y"][1] + 0.03:
                w["state"] = "collected"                                  # in the basket: rides along with the robot
                w["slot"] = self._basket_slot()
                self._place_in_basket(w, pos, q, ecm)
                self._event(t, "collected", weed=self.held, species=w["info"]["species"])
            else:
                w["state"] = "dropped"                                    # lies on the mud where it fell
                w["model"].set_world_pose_cmd(ecm, Pose3d(g[0], g[1], self.truth["mud_z"] + 0.01, 1.4, 0, w["yaw"]))
                self._event(t, "dropped", weed=self.held, x=round(g[0], 3), y=round(g[1], 3))
        else:
            w["state"] = "rooted"; w["root"] = hw.WeedRoot(w["info"]["species"], self.rng)
            self._event(t, "released_rooted", weed=self.held)
        self.held = None

    def post_update(self, info, ecm):
        if not self.ready:
            return
        t = info.sim_time.total_seconds()
        if t >= self.next_pub:
            self.next_pub = t + 0.1
            pos, q = self._base_pose(ecm)
            yaw = math.atan2(2 * (q[0] * q[3] + q[1] * q[2]), 1 - 2 * (q[2] ** 2 + q[3] ** 2))
            st = {}
            for w in self.weeds.values():
                st[w["state"]] = st.get(w["state"], 0) + 1
            msg = dict(t=round(t, 3), x=round(pos[0], 4), y=round(pos[1], 4), z=round(pos[2], 4), yaw=round(yaw, 4),
                       fw=self.connected, weeds=st, rice_hit=len(self.rice_hit), held=self.held, power_w=round(self.power, 1),
                       energy_wh=round(self.energy_j / 3600, 3), vbat=round(self.vbat, 2), soc=round(self.soc, 4),
                       joints=[round(self._jp(j, ecm), 4) for j in self.arm_j],
                       wheels=[round(self._jv(j, ecm), 3) for j in self.wheel_j],
                       grip=round(self._jp(self.fl_j, ecm), 3), duty_w=self.duty_w, duty_a=self.duty_a,
                       events=self.events[-5:])
            if self.capture:
                msg["cap"] = dict(i=self.cap_i, n=len(self.capture), set_t=round(getattr(self, "cap_set_t", 0.0), 3))
            m = StringMsg(); m.data = json.dumps(msg); self.pub.publish(m)
            if self.log and t >= self.next_log:
                self.next_log = t + 0.05
                self.log.write(json.dumps(dict(msg, events=None)) + "\n")


def get_system():
    return WeederSystem()

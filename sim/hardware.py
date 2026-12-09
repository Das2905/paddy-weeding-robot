"""Models of the robot's electronics and of the soil/weeds, used by sim/weeder_system.py (pure Python, unit-tested).

Everything here stands in for physical hardware the firmware would talk to on the real robot:
  - H-bridge + DC gearmotor: T = T_stall * duty (the back-EMF part is the SDF joint damping)
  - JGB37-520 Hall encoder: 11 pulses/rev x4 (quadrature) x 168 gear = 7392 counts per wheel revolution
  - AS5600 12-bit magnetic encoder on each arm pin (yaw, shoulder, elbow, wrist), with a mounting offset
  - hobby servo (roll, gripper): pulse width -> target angle, internal proportional loop, torque-limited
  - MPU6050-like IMU, battery (3S Li-ion, assumed 5 Ah) with a current model I ~ torque
  - soil: compaction resistance at each wheel (study/terramechanics.py)
  - weeds: pull-out resistance until uprooted (barnyard grass 7.5-9.7 N measured in the literature, as report 02;
    the broadleaf and sedge values are assumptions)
The wire format to the firmware is defined here and in firmware/core/hal.h (keep both in step).
"""
import math, struct
import numpy as np

CONTROL_DT = 0.010                     # firmware control period (s)
ENC_CPR = 11 * 4 * 168                 # 7392
AS5600_OFFSET = {"yaw": 1013, "shoulder": 2290, "elbow": 517, "wrist": 3402}   # raw counts at joint angle 0
ARM_JOINTS = ("yaw", "shoulder", "elbow", "wrist")
WHEELS = ("fl", "fr", "rl", "rr")

WHEEL_STALL = 2.45
ARM_STALL = {"yaw": 1.08, "shoulder": 16.19, "elbow": 9.61, "wrist": 1.08}
SERVO_STALL = 1.08
# stall currents (A) and supply voltages: assumed typical values for these motor classes (not from the report)
I_STALL = {"wheel": 1.6, "yaw": 2.5, "shoulder": 4.0, "elbow": 3.5, "wrist": 2.5, "servo": 2.5}
V_SUPPLY = {"wheel": 12.0, "yaw": 6.0, "shoulder": 12.0, "elbow": 7.4, "wrist": 6.0, "servo": 6.0}
P_IDLE = 2.5                           # W: ESP32 + ESP32-CAM + regulators (assumed)
BATTERY_WH = 3 * 3.6 * 5.0             # 3S 5 Ah Li-ion (assumed)

# servo pulse (us) -> angle (rad)
ROLL_US = (500, 2500, -math.pi / 2, math.pi / 2)
GRIP_US_OPEN, GRIP_US_CLOSED = 1000, 2000
GRIP_OPEN, GRIP_CLOSED = 0.60, -0.10   # finger_l angle (finger_r mirrored)

SENS_FMT = "<4sIQ4i4H3f3ffI"           # magic, seq, t_us, enc[4], as5600[4], acc[3], gyro[3], vbat, flags
ACT_FMT = "<4sI4h4h2H"                 # magic, seq, wheel duty[4] (-1000..1000), arm duty[4], servo us[2] (roll, grip)
SENS_SIZE, ACT_SIZE = struct.calcsize(SENS_FMT), struct.calcsize(ACT_FMT)

PULL_FORCE = {"barnyard_grass": (7.5, 9.7), "broadleaf": (3.0, 6.0), "sedge": (4.0, 7.0)}   # N, uniform range
PULL_PEAK_DZ, UPROOT_DZ = 0.008, 0.015      # m: peak resistance after 8 mm, roots free after 15 mm
CAPTURE_R = 0.025                            # m: stem must be within this of the grasp point when the gripper closes
RICE_HIT_R = 0.020                           # m: a rice hill this close to the grasp point is damaged
GRASP_POINT = (0.0103, 0.0, -0.095)          # m, palm frame: between the finger tips


def pack_sensors(seq, t, enc, as5600, acc, gyro, vbat, flags=0):
    return struct.pack(SENS_FMT, b"WSEN", seq, int(t * 1e6), *[int(e) for e in enc], *[int(a) for a in as5600],
                       *[float(x) for x in acc], *[float(x) for x in gyro], float(vbat), flags)


def unpack_actuators(buf):
    if len(buf) != ACT_SIZE:
        return None
    m, seq, *v = struct.unpack(ACT_FMT, buf)
    if m != b"WACT":
        return None
    return dict(seq=seq, wheel=[x / 1000 for x in v[0:4]], arm=[x / 1000 for x in v[4:8]], roll_us=v[8], grip_us=v[9])


def encoder_count(angle):
    c = int(round(angle * ENC_CPR / (2 * math.pi)))
    return (c + 2 ** 31) % 2 ** 32 - 2 ** 31                    # int32 wrap like a hardware counter


def as5600_raw(joint, angle, rng=None):
    raw = angle / (2 * math.pi) * 4096 + AS5600_OFFSET[joint]
    if rng is not None:
        raw += rng.normal(0, 0.6)                               # ~1 LSB noise
    return int(round(raw)) % 4096


def servo_angle_from_us(us, lo_us, hi_us, lo, hi):
    us = min(max(us, lo_us), hi_us)
    return lo + (us - lo_us) / (hi_us - lo_us) * (hi - lo)


def grip_target(us):
    """gripper servo pulse -> finger_l target angle (linear between open and closed pulses)"""
    us = min(max(us, min(GRIP_US_OPEN, GRIP_US_CLOSED)), max(GRIP_US_OPEN, GRIP_US_CLOSED))
    s = (us - GRIP_US_OPEN) / (GRIP_US_CLOSED - GRIP_US_OPEN)
    return GRIP_OPEN + s * (GRIP_CLOSED - GRIP_OPEN)


def servo_torque(target, pos, vel, stall=SERVO_STALL, kp=8.0, kd=0.15):
    """hobby-servo internal loop: proportional with a little damping, saturated at the stall torque"""
    return max(-stall, min(stall, stall * (kp * (target - pos)) - kd * vel))


def motor_current(kind, torque, stall_torque):
    return I_STALL[kind] * min(abs(torque) / stall_torque, 1.0)


class Battery:
    def __init__(self, wh=BATTERY_WH, v_full=12.6, v_empty=9.9, r_int=0.08):
        self.wh, self.used, self.vf, self.ve, self.r = wh, 0.0, v_full, v_empty, r_int

    def step(self, power_w, dt):
        self.used += power_w * dt / 3600
        soc = max(0.0, 1 - self.used / self.wh)
        v_oc = self.ve + (self.vf - self.ve) * soc
        return v_oc - self.r * power_w / v_oc, soc


def soil_resistance(v_long, R_c, v_eps=0.02):
    """compaction (rolling) resistance of one wheel, opposing its forward speed (N, along the heading)"""
    return -R_c * math.tanh(v_long / v_eps)


class WeedRoot:
    """pull-out resistance of a gripped weed: linear to the peak force over 8 mm, then roots break free at 15 mm"""

    def __init__(self, species, rng):
        lo, hi = PULL_FORCE[species]
        self.F = float(rng.uniform(lo, hi)); self.z0 = None; self.free = False

    def force(self, z):
        if self.free:
            return 0.0
        if self.z0 is None:
            self.z0 = z
        dz = z - self.z0
        if dz > UPROOT_DZ:
            self.free = True
            return 0.0
        return -min(max(dz, 0.0) / PULL_PEAK_DZ, 1.0) * self.F     # downward on the gripper

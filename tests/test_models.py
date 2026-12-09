"""Unit tests of the simulation-side models (no Gazebo needed):  ./run.sh pytest -q tests"""
import math, os, re, struct
import numpy as np
import pytest
from sim import hardware as hw
from sim import armkin, camgeom
from study import terramechanics as tm

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))


def test_packet_sizes_match_firmware_structs():
    h = open(f"{ROOT}/firmware/core/hal.h").read()
    s = int(re.search(r"sizeof\(WireSensors\) == (\d+)", h).group(1))
    a = int(re.search(r"sizeof\(WireActuators\) == (\d+)", h).group(1))
    assert hw.SENS_SIZE == s and hw.ACT_SIZE == a


def test_actuator_roundtrip():
    buf = struct.pack(hw.ACT_FMT, b"WACT", 7, 1000, -500, 0, 250, -1000, 1, 2, 3, 1500, 2000)
    a = hw.unpack_actuators(buf)
    assert a["seq"] == 7 and a["wheel"] == [1.0, -0.5, 0.0, 0.25] and a["arm"][0] == -1.0
    assert a["roll_us"] == 1500 and a["grip_us"] == 2000
    assert hw.unpack_actuators(b"XXXX" + buf[4:]) is None and hw.unpack_actuators(buf[:-1]) is None


def test_encoder_counts_and_wrap():
    assert hw.encoder_count(2 * math.pi) == hw.ENC_CPR == 7392
    assert hw.encoder_count(-math.pi) == -3696
    big = hw.encoder_count(2 * math.pi * 300000)            # beyond int32: wraps like a hardware counter
    assert -2 ** 31 <= big < 2 ** 31


def test_as5600_matches_firmware_decoding():
    cfg = open(f"{ROOT}/firmware/core/config.h").read()
    offs = [int(v) for v in re.search(r"AS5600_OFFSET\[NJ\] = \{([^}]*)\}", cfg).group(1).split(",")]
    assert offs == [hw.AS5600_OFFSET[j] for j in hw.ARM_JOINTS]
    for j, off in zip(hw.ARM_JOINTS, offs):
        for q in (-2.5, -0.3, 0.0, 1.2, 2.9):
            raw = hw.as5600_raw(j, q)
            d = (raw - off) % 4096
            d = d - 4096 if d >= 2048 else d                   # firmware: as5600_angle()
            assert abs(d * 2 * math.pi / 4096 - q) < 2 * math.pi / 4096


def test_servo_mappings():
    assert hw.grip_target(hw.GRIP_US_OPEN) == pytest.approx(hw.GRIP_OPEN)
    assert hw.grip_target(hw.GRIP_US_CLOSED) == pytest.approx(hw.GRIP_CLOSED)
    assert hw.servo_angle_from_us(1500, *hw.ROLL_US) == pytest.approx(0.0)
    assert abs(hw.servo_torque(3.0, 0.0, 0.0)) == pytest.approx(hw.SERVO_STALL)   # saturates at stall


def test_weed_root_pull_out():
    r = hw.WeedRoot("barnyard_grass", np.random.default_rng(0))
    assert 7.5 <= r.F <= 9.7                                    # measured range used by report 02
    assert r.force(0.10) == 0.0                                 # first call sets the reference height
    assert r.force(0.104) == pytest.approx(-0.5 * r.F)          # half way to the peak (8 mm)
    assert r.force(0.109) == pytest.approx(-r.F)
    assert r.force(0.1151) == 0.0 and r.free                    # roots break free after 15 mm


def test_soil_resistance_opposes_motion():
    assert hw.soil_resistance(0.3, 2.47) == pytest.approx(-2.47, rel=1e-3)
    assert hw.soil_resistance(-0.3, 2.47) == pytest.approx(2.47, rel=1e-3)
    assert hw.soil_resistance(0.0, 2.47) == 0.0


def test_terramechanics_matches_report_02():
    W = tm.MASS * tm.G / 4
    sm, lg = tm.wheel(W, False), tm.wheel(W, True)
    assert 4 * sm["H"][-1] == pytest.approx(13.6, abs=0.1)      # report 02: H_smooth_max 13.6 N
    assert 4 * lg["H"][-1] == pytest.approx(176.1, abs=0.3)     # report 02: H_lug_max 176.1 N
    assert tm.required_traction() == pytest.approx(18.2, abs=0.1)
    assert sm["sinkage_m"] * 1e3 == pytest.approx(1.7, abs=0.05)
    assert 4 * sm["H"][-1] < tm.required_traction() < 4 * lg["H"][-1]   # smooth fails the 5 % grade, lugged passes


def test_arm_ik_and_carry_pose():
    q = armkin.inverse(0.09, -0.14, 0.56)
    assert q is not None and np.allclose(q, armkin.CARRY, atol=2e-3)
    assert armkin.inverse(0.52, 0.0, 0.0) is not None
    assert armkin.inverse(1.2, 0.0, 0.0) is None                # out of reach


def test_stem_box_centred_on_stem():
    pose = dict(x=0.0, y=0.0, z=0.015, yaw=0.0)
    stem = np.array([0.55, 0.05, 0.03])
    b = camgeom.stem_box(stem, pose)
    u, v = camgeom.world_to_pixel(stem[None], pose)
    assert b is not None and (b[0] + b[2]) / 2 == pytest.approx(u[0]) and (b[1] + b[3]) / 2 == pytest.approx(v[0])
    assert camgeom.stem_box(np.array([-1.0, 0.0, 0.03]), pose) is None   # behind the robot

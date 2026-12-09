"""Python copy of the arm inverse kinematics of firmware/core/kinematics.cpp (dataset capture poses, tests)."""
import math

L1 = (0.1997, 0.0649); L2 = (0.0927, -0.2853); L3 = (0.0194, -0.1594); YAW_X = 0.240; SHOULDER_Z = 0.3646
Q_MIN = (-2.80, -1.60, -2.50, -2.10); Q_MAX = (2.80, 1.10, 1.60, 2.10)
CARRY = (-2.391, -1.512, -0.279, 1.912)


def _w(a):
    return (a + math.pi) % (2 * math.pi) - math.pi


def inverse(x, y, z):
    dx, dy = x - YAW_X, y
    r, zr = math.hypot(dx, dy), z - SHOULDER_Z
    l1, l2, l3 = math.hypot(*L1), math.hypot(*L2), math.hypot(*L3)
    wr, wz = r, zr + l3
    d = math.hypot(wr, wz)
    if d > l1 + l2 - 1e-4 or d < abs(l1 - l2) + 1e-4:
        return None
    c = (l1 * l1 + d * d - l2 * l2) / (2 * l1 * d)
    th1 = math.atan2(wz, wr) + math.acos(max(-1, min(1, c)))
    er, ez = l1 * math.cos(th1), l1 * math.sin(th1)
    th2 = math.atan2(wz - ez, wr - er)
    q1 = math.atan2(L1[1], L1[0]) - th1
    q2 = math.atan2(L2[1], L2[0]) - th2 - q1
    q3 = math.atan2(L3[1], L3[0]) + math.pi / 2 - q1 - q2
    q = (math.atan2(dy, dx), _w(q1), _w(q2), _w(q3))
    return q if all(Q_MIN[i] - 1e-4 <= q[i] <= Q_MAX[i] + 1e-4 for i in range(4)) else None

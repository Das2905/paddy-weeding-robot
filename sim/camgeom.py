"""Geometry of the mast camera (same numbers as firmware/core/config.h and the SDF): world <-> pixel for a robot
pose (x, y, z, yaw) on flat ground. Gazebo camera convention: optical axis +x, image right = -y, image down = -z."""
import math
import numpy as np

W, H, HFOV = 640, 480, 1.15
FX = (W / 2) / math.tan(HFOV / 2); FY = FX; CX, CY = W / 2, H / 2
CAM_POS = np.array([0.2456, 0.13, 0.5316]); CAM_RPY = (0.0, 0.815, -0.255)


def rpy(r, p, y):
    cr, sr, cp, sp, cy, sy = math.cos(r), math.sin(r), math.cos(p), math.sin(p), math.cos(y), math.sin(y)
    return np.array([[cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
                     [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
                     [-sp, cp * sr, cp * cr]])


R_CAM = rpy(*CAM_RPY)


def world_to_pixel(P, pose):
    """P (N, 3) world points; pose dict/tuple (x, y, z, yaw) of base_link -> (u, v) arrays of points in front, or None"""
    x, y, z, yaw = (pose["x"], pose["y"], pose["z"], pose["yaw"]) if isinstance(pose, dict) else pose
    c, s = math.cos(yaw), math.sin(yaw)
    Rr = np.array([[c, -s, 0], [s, c, 0], [0, 0, 1]])
    pr = (np.asarray(P) - np.array([x, y, z])) @ Rr          # robot frame (R^T p as row vectors)
    pc = (pr - CAM_POS) @ R_CAM                              # camera frame
    front = pc[:, 0] > 0.05
    if not front.any():
        return None
    pc = pc[front]
    return CX - FX * pc[:, 1] / pc[:, 0], CY - FY * pc[:, 2] / pc[:, 0]


STEM_BOX = 0.07          # m: side of the ground square around the stem base that the detector learns as a box


def stem_box(stem, pose, side=STEM_BOX):
    """box (x1, y1, x2, y2) around the projected ground square centred on the stem base; None if the stem base is
    outside the image. The box centre is the projection of the stem base (boxes are clipped to the image)."""
    uv = world_to_pixel(np.asarray(stem, float)[None], pose)
    if uv is None:
        return None
    u0, v0 = float(uv[0][0]), float(uv[1][0])
    if not (0 <= u0 < W and 0 <= v0 < H):
        return None
    h = side / 2
    sq = np.array(stem, float) + np.array([[-h, -h, 0], [h, -h, 0], [h, h, 0], [-h, h, 0]])
    u, v = world_to_pixel(sq, pose)
    hw, hh = (u.max() - u.min()) / 2, (v.max() - v.min()) / 2       # symmetric about the stem pixel
    return [max(u0 - hw, 0.0), max(v0 - hh, 0.0), min(u0 + hw, W - 1.0), min(v0 + hh, H - 1.0)]

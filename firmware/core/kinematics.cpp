#include "kinematics.h"
#include <cmath>
#include "config.h"
#include "control.h"

namespace weeder {
using namespace cfg;

namespace {
// rotation by q about +y in the (r, z) arm plane: positive q turns r towards -z
inline void rot(float q, float r, float z, float& ro, float& zo) {
  float c = std::cos(q), s = std::sin(q);
  ro = r * c + z * s;
  zo = -r * s + z * c;
}
// tool vector angle (CCW from +r) at zero pose; the gripper is vertical when q1+q2+q3 = TOOL_ANG + pi/2
const float TOOL_ANG = std::atan2(L3Z, L3R);
const float A1 = std::atan2(L1Z, L1R), A2 = std::atan2(L2Z, L2R);
const float LEN1 = std::hypot(L1R, L1Z), LEN2 = std::hypot(L2R, L2Z), LEN3 = std::hypot(L3R, L3Z);
}  // namespace

bool within_limits(const Joints& q) {
  for (int i = 0; i < NJ; ++i)
    if (q[i] < Q_MIN[i] - 1e-4f || q[i] > Q_MAX[i] + 1e-4f) return false;
  return true;
}

Vec3 forward(const Joints& q) {
  float er, ez, wr, wz, gr, gz;
  rot(q[1], L1R, L1Z, er, ez);
  rot(q[1] + q[2], L2R, L2Z, wr, wz);
  rot(q[1] + q[2] + q[3], L3R, L3Z, gr, gz);
  float r = er + wr + gr, z = SHOULDER_Z + ez + wz + gz;
  return {YAW_X + r * std::cos(q[0]), r * std::sin(q[0]), z};
}

bool inverse(const Vec3& p, Joints& q) {
  float dx = p.x - YAW_X, dy = p.y;
  float r = std::hypot(dx, dy), z = p.z - SHOULDER_Z;
  q[0] = std::atan2(dy, dx);
  // wrist pin position: grasp point + tool length straight up
  float wr = r, wz = z + LEN3;
  float d = std::hypot(wr, wz);
  if (d > LEN1 + LEN2 - 1e-4f || d < std::fabs(LEN1 - LEN2) + 1e-4f) return false;
  float beta = std::atan2(wz, wr);
  float c = (LEN1 * LEN1 + d * d - LEN2 * LEN2) / (2 * LEN1 * d);
  float th1 = beta + std::acos(std::fmax(-1.f, std::fmin(1.f, c)));    // elbow up
  float er = LEN1 * std::cos(th1), ez = LEN1 * std::sin(th1);
  float th2 = std::atan2(wz - ez, wr - er);
  q[1] = A1 - th1;
  q[2] = A2 - th2 - q[1];
  float phi = TOOL_ANG + PI / 2;          // sum of pitch joints for a vertical gripper
  q[3] = phi - q[1] - q[2];
  for (int i = 1; i < 4; ++i) q[i] = wrap_pi(q[i]);
  return within_limits(q);
}

Joints gravity_torque(const Joints& q) {
  // gravity moment about each pitch joint = sum m g (horizontal arm of the downstream centres); motor holds -that
  float s1 = q[1], s2 = q[1] + q[2], s3 = q[1] + q[2] + q[3];
  float er, ez, wr, wz, c1r, c1z, c2r, c2z, c3r, c3z;
  rot(s1, L1R, L1Z, er, ez);
  rot(s2, L2R, L2Z, wr, wz);
  rot(s1, C1R, C1Z, c1r, c1z);
  rot(s2, C2R, C2Z, c2r, c2z);
  rot(s3, C3R, C3Z, c3r, c3z);
  float x1 = c1r, x2 = er + c2r, x3 = er + wr + c3r;   // horizontal positions from the shoulder
  float xe = er, xw = er + wr;
  // positive q pitches down, so gravity on a mass in front (x > 0) drives +q; the motor must give -m g x
  Joints t{0, 0, 0, 0};
  t[1] = -G * (M1 * x1 + M2 * x2 + M3 * x3);
  t[2] = -G * (M2 * (x2 - xe) + M3 * (x3 - xe));
  t[3] = -G * (M3 * (x3 - xw));
  (void)c1z; (void)c2z; (void)c3z; (void)ez; (void)wz;
  return t;
}

// ------------------------------------------------------------------------------------------- camera
namespace {
struct Mat3 { float m[3][3]; };
Mat3 rpy(float r, float p, float y) {
  float cr = std::cos(r), sr = std::sin(r), cp = std::cos(p), sp = std::sin(p), cy = std::cos(y), sy = std::sin(y);
  return {{{cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr},
           {sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr},
           {-sp, cp * sr, cp * cr}}};
}
const Mat3 RC = rpy(CAM_ROLL, CAM_PITCH, CAM_YAW);
const float FX = (CAM_W / 2.f) / std::tan(CAM_HFOV / 2), FY = FX, CX = CAM_W / 2.f, CY = CAM_H / 2.f;
}  // namespace

bool pixel_to_ground(float u, float v, float ground_z, Vec3& out) {
  // Gazebo camera: optical axis +x, image right = -y, image down = -z (sensor frame)
  float dc[3] = {1.f, -(u - CX) / FX, -(v - CY) / FY};
  float d[3];
  for (int i = 0; i < 3; ++i) d[i] = RC.m[i][0] * dc[0] + RC.m[i][1] * dc[1] + RC.m[i][2] * dc[2];
  if (d[2] > -1e-4f) return false;
  float t = (ground_z - CAM_Z) / d[2];
  out = {CAM_X + t * d[0], CAM_Y + t * d[1], ground_z};
  return true;
}

bool ground_to_pixel(const Vec3& p, float& u, float& v) {
  float w[3] = {p.x - CAM_X, p.y - CAM_Y, p.z - CAM_Z};
  float c[3];
  for (int i = 0; i < 3; ++i) c[i] = RC.m[0][i] * w[0] + RC.m[1][i] * w[1] + RC.m[2][i] * w[2];   // R^T w
  if (c[0] <= 1e-4f) return false;
  u = CX - FX * c[1] / c[0];
  v = CY - FY * c[2] / c[0];
  return true;
}

}  // namespace weeder

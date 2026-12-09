// Unit tests of the firmware core (no hardware, no simulator).  ctest  or  ./build/fw/test_core
#include <cmath>
#include <cstdio>
#include <cstring>
#include <string>
#include <vector>
#include "../core/config.h"
#include "../core/control.h"
#include "../core/json.h"
#include "../core/kinematics.h"
#include "../core/robot.h"

using namespace weeder;
static int fails = 0, checks = 0;
#define CHECK(c, ...) do { ++checks; if (!(c)) { ++fails; std::printf("FAIL %s:%d  ", __FILE__, __LINE__); std::printf(__VA_ARGS__); std::printf("\n"); } } while (0)

static void test_pid() {
  Pid p(1.0f, 10.0f, 0.0f, 0.5f, 1.0f);
  for (int i = 0; i < 1000; ++i) p.update(10.0f, 0, 0, 0.01f);      // saturated: integrator must not wind up
  CHECK(std::fabs(p.integral()) <= 0.5f + 1e-6f, "integrator clamp %f", p.integral());
  float u = p.update(-0.1f, 0, 0, 0.01f);
  CHECK(u < 0.6f, "recovers after saturation u=%f", u);
  // first-order plant y' = (u - y)/tau with PI: zero steady-state error
  Pid q(2.0f, 8.0f, 0.0f, 1.0f, 5.0f);
  float y = 0;
  for (int i = 0; i < 2000; ++i) { float uu = q.update(1.0f - y, 0, 0, 0.01f); y += (uu - y) * 0.01f / 0.2f; }
  CHECK(std::fabs(y - 1.0f) < 1e-3f, "PI steady state y=%f", y);
}

static void test_trapezoid() {
  Trapezoid t; t.plan(1.0f, 0.5f, 1.0f);
  float s, sd; t.at(t.T, s, sd);
  CHECK(std::fabs(s - 1.0f) < 1e-5f && sd == 0, "end s=%f", s);
  CHECK(std::fabs(t.T - 2.5f) < 1e-4f, "T=%f (expected 2.5)", t.T);
  float T0 = t.T; t.stretch(4.0f); t.at(2.0f, s, sd);
  CHECK(std::fabs(t.T - 4.0f) < 1e-5f && std::fabs(s - 0.5f) < 1e-3f, "stretch mid s=%f T0=%f", s, T0);
  Trapezoid tri; tri.plan(0.1f, 1.0f, 1.0f);                       // too short to reach vmax
  CHECK(tri.tc <= 1e-6f && std::fabs(tri.v - std::sqrt(0.1f)) < 1e-4f, "triangle v=%f", tri.v);
}

static void test_kinematics() {
  // zero pose = CAD pose: grasp point at (551.8, 0, -15.2) mm
  Vec3 p = forward({0, 0, 0, 0});
  CHECK(std::fabs(p.x - 0.5518f) < 1e-3f && std::fabs(p.z + 0.0152f) < 1e-3f, "FK zero (%f %f %f)", p.x, p.y, p.z);
  // IK round trip over the work window
  int n = 0, bad = 0;
  for (float x = cfg::WORK_X_MIN; x <= cfg::WORK_X_MAX + 1e-6f; x += 0.02f)
    for (float y = -cfg::WORK_Y; y <= cfg::WORK_Y + 1e-6f; y += 0.04f)
      for (float z : {cfg::GROUND_Z + cfg::GRASP_DZ, cfg::GROUND_Z + cfg::PREGRASP_DZ, cfg::GROUND_Z + cfg::LIFT_DZ}) {
        if (std::hypot(x - cfg::YAW_X, y) > cfg::REACH_R) continue;
        Joints q; ++n;
        if (!inverse({x, y, z}, q)) { ++bad; continue; }
        Vec3 f = forward(q);
        float e = std::sqrt((f.x - x) * (f.x - x) + (f.y - y) * (f.y - y) + (f.z - z) * (f.z - z));
        if (e > 1e-4f) { ++bad; std::printf("  IK err %.2e at %.2f %.2f %.2f\n", e, x, y, z); }
      }
  CHECK(bad == 0 && n > 50, "IK round trip: %d of %d failed", bad, n);
  // basket pose and the carry pose are valid; the carry pose keeps the arm above and behind the camera's view
  Joints q;
  CHECK(inverse({0.09f, -0.14f, 0.56f}, q), "basket pose reachable");
  Joints carry = {-2.391f, -1.512f, -0.279f, 1.912f};
  for (int i = 0; i < 4; ++i) CHECK(std::fabs(q[i] - carry[i]) < 2e-3f, "carry = basket IK, joint %d: %f vs %f", i, q[i], carry[i]);
}

static void test_gravity() {
  // numerical check: torque = -dV/dq of the potential energy of the three centres of mass
  auto V = [](const Joints& q) {
    float s1 = q[1], s2 = q[1] + q[2], s3 = s2 + q[3];
    auto z = [](float a, float r, float zz) { return -r * std::sin(a) + zz * std::cos(a); };
    float ez = z(s1, cfg::L1R, cfg::L1Z), wz = ez + z(s2, cfg::L2R, cfg::L2Z);
    return cfg::G * (cfg::M1 * z(s1, cfg::C1R, cfg::C1Z) + cfg::M2 * (ez + z(s2, cfg::C2R, cfg::C2Z)) + cfg::M3 * (wz + z(s3, cfg::C3R, cfg::C3Z)));
  };
  Joints q{0, -0.4f, 0.7f, 0.2f};
  Joints t = gravity_torque(q);
  for (int i = 1; i < 4; ++i) {
    Joints a = q, b = q; a[i] += 1e-3f; b[i] -= 1e-3f;
    float dV = (V(a) - V(b)) / 2e-3f;          // motor torque to hold = +dV/dq
    CHECK(std::fabs(t[i] - dV) < 2e-3f, "gravity joint %d: %f vs %f", i, t[i], dV);
  }
}

static void test_camera() {
  int bad = 0;
  for (float x = 0.45f; x < 1.6f; x += 0.1f)
    for (float y = -0.3f; y <= 0.3f; y += 0.1f) {
      float u, v; Vec3 g;
      if (!ground_to_pixel({x, y, cfg::GROUND_Z}, u, v)) { ++bad; continue; }
      if (!pixel_to_ground(u, v, cfg::GROUND_Z, g) || std::hypot(g.x - x, g.y - y) > 1e-4f) ++bad;
    }
  CHECK(bad == 0, "camera round trip failures %d", bad);
  float u, v;
  ground_to_pixel({0.52f, 0.0f, cfg::GROUND_Z}, u, v);
  CHECK(u > 0 && u < cfg::CAM_W && v > 0 && v < cfg::CAM_H, "work window centre visible: u=%f v=%f", u, v);
}

static void test_json() {
  Json j;
  CHECK(Json::parse("{\"t\":\"det\",\"ts\":1.5e6,\"boxes\":[[1,0.9,10,20,30,40],[0,0.5,1,2,3,4]],\"ok\":true}", j), "parse");
  CHECK(j.string("t") == "det" && j.number("ts") == 1.5e6 && j.boolean("ok"), "fields");
  const Json* b = j.get("boxes");
  CHECK(b && b->items.size() == 2 && b->items[0].items[4].num == 30, "nested array");
  CHECK(!Json::parse("{\"a\":1,", j), "rejects truncated");
  CHECK(!Json::parse("{\"a\":[1,2}", j), "rejects bad array");
  std::string w = JsonWriter().begin().str("t", "x").num("v", 1.23456, 2).end();
  CHECK(w == "{\"t\":\"x\",\"v\":1.23}", "writer %s", w.c_str());
}

// closed-loop smoke test of the Robot on an ideal plant: arm joints follow their duty with the motor model
static void test_robot_loop() {
  Robot r;
  HalInputs in;
  HalOutputs out;
  float q[4] = {0, 0, 0, 0}, qd[4] = {0, 0, 0, 0};
  const float J[4] = {0.10f, 0.18f, 0.07f, 0.003f};
  auto raw = [](int i, float a) { int v = (int)std::lround(a / (2 * cfg::PI) * 4096 + cfg::AS5600_OFFSET[i]) % 4096; return (uint16_t)(v < 0 ? v + 4096 : v); };
  std::vector<std::string> rep;
  r.on_message("{\"t\":\"mode\",\"m\":\"manual\"}", rep);
  for (int k = 0; k < 600; ++k) {               // 6 s: fold to carry
    in.t_us = (uint64_t)(k + 1) * 10000;
    for (int i = 0; i < 4; ++i) in.as5600[i] = raw(i, q[i]);
    r.step(in, out);
    Joints tg = gravity_torque({q[0], q[1], q[2], q[3]});
    for (int i = 0; i < 4; ++i)                  // motor: T = Ts (d - w/w0); load: gravity
      for (int s = 0; s < 10; ++s) {
        float T = cfg::STALL[i] * (out.arm_duty[i] - qd[i] / cfg::W0[i]) - tg[i];
        qd[i] += T / J[i] * 0.001f; q[i] += qd[i] * 0.001f;
      }
    if (k % 10 == 0) r.on_message("{\"t\":\"ping\",\"id\":1}", rep);
  }
  CHECK(std::fabs(q[0] + 2.391f) < 0.02f && std::fabs(q[1] + 1.512f) < 0.02f && std::fabs(q[3] - 1.912f) < 0.03f,
        "carry reached q=%f %f %f %f", q[0], q[1], q[2], q[3]);
  CHECK(r.mode() == Robot::MANUAL, "manual mode");
  // drive watchdog: one drive command, then silence -> wheels commanded to stop
  r.on_message("{\"t\":\"drive\",\"v\":0.2,\"w\":0}", rep);
  for (int k = 600; k < 700; ++k) { in.t_us = (uint64_t)(k + 1) * 10000; r.step(in, out); }
  CHECK(std::fabs(r.drive().v_ref()) < 1e-3f, "drive watchdog stops (v_ref %f)", r.drive().v_ref());
  CHECK(r.telemetry().find("\"mode\":\"manual\"") != std::string::npos, "telemetry");
}

int main() {
  test_pid(); test_trapezoid(); test_kinematics(); test_gravity(); test_camera(); test_json(); test_robot_loop();
  std::printf("%d checks, %d failed\n", checks, fails);
  return fails ? 1 : 0;
}

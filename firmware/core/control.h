// Small control building blocks: PID with anti-windup and derivative on measurement, low-pass, rate limiter,
// synchronised trapezoidal profiles.
#pragma once
#include <algorithm>
#include <cmath>

namespace weeder {

inline float clampf(float v, float lo, float hi) { return v < lo ? lo : (v > hi ? hi : v); }
inline float wrap_pi(float a) {
  while (a > 3.14159265f) a -= 6.2831853f;
  while (a < -3.14159265f) a += 6.2831853f;
  return a;
}

// u = ff + Kp e + Ki integral(e) + Kd (rate_ref - rate_meas); integrator clamped and frozen while the output
// saturates in the same direction (anti-windup).
class Pid {
 public:
  Pid() = default;
  Pid(float kp, float ki, float kd, float i_lim, float out_lim) : kp_(kp), ki_(ki), kd_(kd), i_lim_(i_lim), out_lim_(out_lim) {}
  float update(float err, float rate_err, float ff, float dt) {
    float u_noi = ff + kp_ * err + kd_ * rate_err;
    float i_new = clampf(i_ + ki_ * err * dt, -i_lim_, i_lim_);
    float u = u_noi + i_new;
    bool sat_hi = u > out_lim_, sat_lo = u < -out_lim_;
    if (!((sat_hi && err > 0) || (sat_lo && err < 0))) i_ = i_new;   // conditional integration
    u = clampf(u_noi + i_, -out_lim_, out_lim_);
    last_ = u;
    return u;
  }
  void reset() { i_ = 0; }
  float integral() const { return i_; }
  float last() const { return last_; }
  void gains(float kp, float ki, float kd) { kp_ = kp; ki_ = ki; kd_ = kd; }

 private:
  float kp_ = 0, ki_ = 0, kd_ = 0, i_lim_ = 1, out_lim_ = 1, i_ = 0, last_ = 0;
};

class LowPass {
 public:
  explicit LowPass(float tau = 0.05f) : tau_(tau) {}
  float update(float x, float dt) {
    if (!init_) { y_ = x; init_ = true; }
    y_ += (x - y_) * dt / (tau_ + dt);
    return y_;
  }
  float value() const { return y_; }
  void reset(float v = 0) { y_ = v; init_ = true; }

 private:
  float tau_, y_ = 0;
  bool init_ = false;
};

class RateLimiter {
 public:
  explicit RateLimiter(float rate = 1) : rate_(rate) {}
  float update(float target, float dt) {
    float d = clampf(target - y_, -rate_ * dt, rate_ * dt);
    y_ += d;
    return y_;
  }
  float value() const { return y_; }
  void reset(float v = 0) { y_ = v; }

 private:
  float rate_, y_ = 0;
};

// trapezoidal (or triangular) velocity profile over distance D >= 0 with limits v, a; s(t) in [0, D]
struct Trapezoid {
  float D = 0, v = 1, a = 1, ta = 0, tc = 0, T = 0;
  void plan(float dist, float vmax, float amax) {
    D = std::fabs(dist); a = amax; v = vmax;
    if (D <= 0) { ta = tc = T = 0; return; }
    if (D < v * v / a) { v = std::sqrt(D * a); }   // triangular
    ta = v / a; tc = D / v - ta; T = 2 * ta + tc;
  }
  // stretch to a longer duration T2 (synchronised moves): keep the acceleration share, lower v and a
  void stretch(float T2) {
    if (T2 <= T || D <= 0) return;
    float k = ta / T;                     // fraction accelerating
    if (k <= 0) k = 0.5f;
    ta = k * T2; tc = T2 - 2 * ta; v = D / (ta + tc); a = v / ta; T = T2;
  }
  void at(float t, float& s, float& sd) const {
    if (D <= 0 || t >= T) { s = D; sd = 0; return; }
    if (t <= 0) { s = 0; sd = 0; return; }
    if (t < ta) { s = 0.5f * a * t * t; sd = a * t; }
    else if (t < ta + tc) { s = 0.5f * a * ta * ta + v * (t - ta); sd = v; }
    else { float r = T - t; s = D - 0.5f * a * r * r; sd = a * r; }
  }
};

}  // namespace weeder

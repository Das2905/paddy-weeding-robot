#include "motion.h"
#include <cmath>
#include "config.h"

namespace weeder {
using namespace cfg;

// ============================================================================================ drive
Drive::Drive() : v_lim_(ACC_MAX), w_lim_(WACC_MAX) {
  for (int i = 0; i < 4; ++i) {
    pid_[i] = Pid(WHEEL_KP, WHEEL_KI, WHEEL_KD, 0.6f, 1.0f);
    speed_f_[i] = LowPass(WHEEL_SPEED_TAU);
  }
}

bool Drive::stopped() const {
  return std::fabs(v_meas_) < 0.01f && std::fabs(w_meas_) < 0.03f && std::fabs(v_lim_.value()) < 1e-3f;
}

void Drive::step(const HalInputs& in, float dt, HalOutputs& out) {
  // wheel speeds from the encoders (int32 difference handles counter wrap)
  for (int i = 0; i < 4; ++i) {
    int32_t d = init_ ? (int32_t)((uint32_t)in.enc[i] - (uint32_t)last_enc_[i]) : 0;
    last_enc_[i] = in.enc[i];
    ws_[i] = speed_f_[i].update(d * (2 * PI / ENC_CPR) / dt, dt);
  }
  init_ = true;
  // references: rate-limited v, w -> skid-steer wheel speeds
  float v = v_lim_.update(clampf(v_cmd_, -V_MAX, V_MAX), dt);
  float w = w_lim_.update(clampf(w_cmd_, -W_MAX, W_MAX), dt);
  float half = 0.5f * TRACK * SKID_FACTOR;
  float wl = (v - w * half) / WHEEL_R, wr = (v + w * half) / WHEEL_R;
  float ref[4] = {wl, wr, wl, wr};   // fl fr rl rr
  bool brake = std::fabs(v) < 1e-3f && std::fabs(w) < 1e-3f && std::fabs(v_cmd_) < 1e-3f && std::fabs(w_cmd_) < 1e-3f;
  for (int i = 0; i < 4; ++i) {
    wref_[i] = ref[i];
    float ff = ref[i] / WHEEL_W0;                       // back-EMF: duty that gives this speed unloaded
    duty_[i] = pid_[i].update(ref[i] - ws_[i], 0, ff, dt);
    out.wheel_duty[i] = duty_[i];
  }
  // odometry: speed from the wheels, heading from the gyro (skid steering makes wheel-based yaw unreliable)
  float vl = 0.5f * (ws_[0] + ws_[2]) * WHEEL_R, vr = 0.5f * (ws_[1] + ws_[3]) * WHEEL_R;
  v_meas_ = 0.5f * (vl + vr);
  bool still = std::fabs(vl) < 0.002f && std::fabs(vr) < 0.002f && brake;
  still_t_ = still ? still_t_ + dt : 0;
  if (still_t_ > 0.5f) gyro_bias_ += (in.gyro[2] - gyro_bias_) * dt / 2.0f;   // learn the bias at standstill
  w_meas_ = in.gyro[2] - gyro_bias_;
  odom_.th = wrap_pi(odom_.th + w_meas_ * dt);
  odom_.x += v_meas_ * std::cos(odom_.th) * dt;
  odom_.y += v_meas_ * std::sin(odom_.th) * dt;
  dist_ += std::fabs(v_meas_) * dt;
}

// ============================================================================================ arm
Arm::Arm() {
  for (int i = 0; i < NJ; ++i) {
    pid_[i] = Pid(KP[i], KI[i], KD[i], I_LIM, 1.0f);
    vel_f_[i] = LowPass(0.02f);
  }
}

static float as5600_angle(int i, uint16_t raw) {
  int d = ((int)raw - AS5600_OFFSET[i]) % 4096;
  if (d >= 2048) d -= 4096;
  if (d < -2048) d += 4096;
  return d * (2 * PI / 4096);
}

void Arm::hold() { move_ = HOLD; qdref_ = {0, 0, 0, 0}; }

bool Arm::move_joints(const Joints& target, float speed_scale) {
  if (!within_limits(target)) return false;
  if (!init_) { pending_ = true; pending_q_ = target; pending_scale_ = speed_scale; return true; }   // after 1st reading
  q0_ = qref_; q1_ = target; T_ = 0;
  for (int i = 0; i < NJ; ++i) {
    prof_[i].plan(q1_[i] - q0_[i], VMAX[i] * speed_scale, AMAX[i] * speed_scale);
    T_ = std::fmax(T_, prof_[i].T);
  }
  for (int i = 0; i < NJ; ++i) prof_[i].stretch(T_);   // all joints start and arrive together
  t_ = 0; move_ = JOINT;
  return true;
}

bool Arm::move_to(const Vec3& p) {
  Joints q;
  if (!inverse(p, q)) return false;
  return move_joints(q);
}

bool Arm::move_line(const Vec3& p, float speed) {
  Joints q;
  if (!init_ || !inverse(p, q)) return false;
  p0_ = forward(qref_); p1_ = p;
  float D = std::sqrt((p1_.x - p0_.x) * (p1_.x - p0_.x) + (p1_.y - p0_.y) * (p1_.y - p0_.y) + (p1_.z - p0_.z) * (p1_.z - p0_.z));
  lin_.plan(D, speed, 4 * speed);
  t_ = 0; move_ = LINEAR;
  return true;
}

void Arm::step(const HalInputs& in, float dt, HalOutputs& out) {
  for (int i = 0; i < NJ; ++i) {
    float a = as5600_angle(i, in.as5600[i]);
    if (init_) {
      float d = wrap_pi(a - last_q_[i]);
      qd_[i] = vel_f_[i].update(d / dt, dt);
    }
    last_q_[i] = a; q_[i] = a;
  }
  if (!init_) {                                // start by holding wherever the arm is
    qref_ = q_; init_ = true;
    if (pending_) { pending_ = false; move_joints(pending_q_, pending_scale_); }
  }
  // reference
  Joints prev = qref_;
  if (move_ == JOINT) {
    t_ += dt;
    for (int i = 0; i < NJ; ++i) {
      float s, sd;
      prof_[i].at(t_, s, sd);
      float sign = q1_[i] >= q0_[i] ? 1.f : -1.f;
      qref_[i] = q0_[i] + sign * s;
      qdref_[i] = sign * sd;
    }
    if (t_ >= T_) { qref_ = q1_; move_ = HOLD; qdref_ = {0, 0, 0, 0}; }
  } else if (move_ == LINEAR) {
    t_ += dt;
    float s, sd;
    lin_.at(t_, s, sd);
    float f = lin_.D > 0 ? s / lin_.D : 1.f;
    Vec3 p{p0_.x + f * (p1_.x - p0_.x), p0_.y + f * (p1_.y - p0_.y), p0_.z + f * (p1_.z - p0_.z)};
    Joints qn;
    if (inverse(p, qn)) {
      qref_ = qn;
      for (int i = 0; i < NJ; ++i) qdref_[i] = wrap_pi(qref_[i] - prev[i]) / dt;
    } else {
      move_ = HOLD; qdref_ = {0, 0, 0, 0};
    }
    if (t_ >= lin_.T && move_ == LINEAR) { move_ = HOLD; qdref_ = {0, 0, 0, 0}; }
  }
  // control: PID on the joint angle + feed-forward (back-EMF for the reference speed, gravity)
  Joints tg = gravity_torque(q_);
  err_max_ = 0;
  float tau_ext[NJ];
  for (int i = 0; i < NJ; ++i) {
    float e = wrap_pi(qref_[i] - q_[i]);
    err_max_ = std::fmax(err_max_, std::fabs(e));
    float ff = qdref_[i] / W0[i] + tg[i] / STALL[i];
    duty_[i] = pid_[i].update(e, qdref_[i] - qd_[i], ff, dt);
    out.arm_duty[i] = duty_[i];
    tau_ext[i] = (duty_[i] - ff) * STALL[i];          // torque beyond the model: the outside load (+ model error)
  }
  // tool force along z by least squares through the vertical row of the Jacobian (numerical; yaw does not move z)
  {
    const float h = 1e-3f;
    float z0 = forward(q_).z, num = 0, den = 0;
    for (int i = 1; i < NJ; ++i) {
      Joints qh = q_; qh[i] += h;
      float jz = (forward(qh).z - z0) / h;
      num += jz * tau_ext[i]; den += jz * jz;
    }
    // tau = J^T F: a downward pull on the tool (F_z < 0) needs tau = -jz F; report the pull as positive
    load_ = load_f_.update(den > 1e-6f ? num / den : 0.0f, dt);
  }
  stall_t_ = (move_ != HOLD && err_max_ > 0.12f) ? stall_t_ + dt : 0;
  out.grip_us = grip_closed_ ? GRIP_CLOSED_US : GRIP_OPEN_US;
  out.roll_us = ROLL_CENTER_US;
}

}  // namespace weeder

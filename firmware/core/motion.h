// Drive (skid steer, per-wheel speed PID, odometry) and arm (joint PID with feed-forward, coordinated joint moves,
// straight-line moves with the gripper vertical).
#pragma once
#include <array>
#include "control.h"
#include "hal.h"
#include "kinematics.h"

namespace weeder {

struct Pose2 { float x = 0, y = 0, th = 0; };

class Drive {
 public:
  Drive();
  void command(float v, float w) { v_cmd_ = v; w_cmd_ = w; }
  void step(const HalInputs& in, float dt, HalOutputs& out);
  const Pose2& odom() const { return odom_; }
  float v() const { return v_meas_; }
  float w() const { return w_meas_; }
  float v_ref() const { return v_lim_.value(); }
  float w_ref() const { return w_lim_.value(); }
  bool stopped() const;
  const float* wheel_speed() const { return ws_; }
  const float* wheel_ref() const { return wref_; }
  const float* duty() const { return duty_; }
  float distance() const { return dist_; }

 private:
  float v_cmd_ = 0, w_cmd_ = 0;
  RateLimiter v_lim_, w_lim_;
  Pid pid_[4];
  LowPass speed_f_[4];
  int32_t last_enc_[4] = {0, 0, 0, 0};
  bool init_ = false;
  float ws_[4] = {0, 0, 0, 0}, wref_[4] = {0, 0, 0, 0}, duty_[4] = {0, 0, 0, 0};
  float v_meas_ = 0, w_meas_ = 0, dist_ = 0, gyro_bias_ = 0, still_t_ = 0;
  Pose2 odom_;
};

class Arm {
 public:
  enum Move { HOLD, JOINT, LINEAR };
  Arm();
  void step(const HalInputs& in, float dt, HalOutputs& out);
  bool move_joints(const Joints& target, float speed_scale = 1.0f);
  bool move_to(const Vec3& p);                       // coordinated joint move to an IK pose
  bool move_line(const Vec3& p, float speed);        // straight line, gripper vertical
  void hold();                                       // hold the current reference
  bool busy() const { return move_ != HOLD; }
  void grip(bool closed) { grip_closed_ = closed; }
  bool grip_closed() const { return grip_closed_; }
  const Joints& q() const { return q_; }
  const Joints& qref() const { return qref_; }
  Vec3 tool() const { return forward(q_); }
  Vec3 tool_ref() const { return forward(qref_); }
  float track_error() const { return err_max_; }     // max |qref - q| over the joints, now
  float stall_time() const { return stall_t_; }      // s the tracking error has been large during a move
  const float* duty() const { return duty_; }
  bool ready() const { return init_; }
  // vertical force at the tool that the joint controllers are working against, beyond gravity and the reference
  // speed (N, + = pulling the tool down), from the PID effort and the arm Jacobian; low-passed
  float load() const { return load_; }

 private:
  Move move_ = HOLD;
  Joints q_{}, qd_{}, qref_{}, qdref_{}, q0_{}, q1_{};
  Trapezoid prof_[4];
  Trapezoid lin_;
  Vec3 p0_, p1_;
  float t_ = 0, T_ = 0, err_max_ = 0, stall_t_ = 0;
  Pid pid_[4];
  LowPass vel_f_[4];
  Joints last_q_{};
  bool init_ = false, grip_closed_ = false, pending_ = false;
  Joints pending_q_{};
  float pending_scale_ = 1;
  float duty_[4] = {0, 0, 0, 0};
  float load_ = 0;
  LowPass load_f_;
};

}  // namespace weeder

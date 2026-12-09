// Top level of the firmware: modes, phone link (JSON over WebSocket), weed map, weeding sequence, telemetry.
//
// The phone app runs the weed detector on the camera images and sends the boxes ("det" messages) with the capture
// time of the image. The firmware turns each box into a ground position (camera geometry + the robot pose at that
// time), keeps a weed map in the odometry frame, stops the robot when a confirmed weed reaches the arm, pulls it
// (descend, grip, pull, drop into the basket) and drives on. In manual mode the phone drives (joystick) and can
// send a single weed to pull by tapping it in the image.
#pragma once
#include <string>
#include <vector>
#include "hal.h"
#include "json.h"
#include "motion.h"

namespace weeder {

struct MapWeed {
  int id = 0;
  float x = 0, y = 0;          // odometry frame (m)
  int hits = 0, cls = 1;
  float conf = 0;
  enum State { SEEN, CONFIRMED, DONE, FAILED, MISSED, NEAR_RICE, EMPTY } state = SEEN;   // EMPTY: pull felt no root
  int attempts = 0;
  int hits_after = 0;          // detections after an attempt (a pulled weed should not be seen again)
  float conf_after = 0;        // best confidence among them
  bool pulled_before = false;  // retried after a pull that felt a root (the counter gave it back)
  bool last_still = false;     // last hit came from a frame taken standing still
};

class Robot {
 public:
  enum Mode { IDLE, MANUAL, AUTO, FAULT };
  enum Phase { P_NONE, P_DRIVE, P_STOPPING, P_SETTLE, P_CYCLE, P_VERIFY, P_CARRY, P_DONE };
  enum Cycle { C_NONE, C_PREGRASP, C_DESCEND, C_CLOSE, C_PULL, C_BASKET, C_RELEASE };

  void step(const HalInputs& in, HalOutputs& out);
  // one message from the phone; replies (if any) are appended to `replies`
  void on_message(const std::string& text, std::vector<std::string>& replies);
  bool telemetry_due();
  std::string telemetry() const;
  double now() const { return t_; }

  // for tests
  const std::vector<MapWeed>& weeds() const { return weeds_; }
  Mode mode() const { return mode_; }
  Phase phase() const { return phase_; }
  const Drive& drive() const { return drive_; }
  const Arm& arm() const { return arm_; }

 private:
  void add_detection(double ts, int cls, float conf, float u, float v, bool still);
  Pose2 pose_at(double ts) const;
  Vec3 to_robot(float x, float y) const;
  bool reachable(const Vec3& p) const;
  void auto_step(float dt);
  void cycle_step(float dt);
  void start_cycle(int weed_index);
  bool next_target();
  void stop_all(const char* why);

  Drive drive_;
  Arm arm_;
  Mode mode_ = IDLE;
  Phase phase_ = P_NONE;
  Cycle cycle_ = C_NONE;
  double t_ = 0, last_msg_t_ = -1e9, last_drive_t_ = -1e9, phase_t_ = 0, cycle_t_ = 0, next_tel_ = 0;
  float man_v_ = 0, man_w_ = 0;
  // auto
  float lane_len_ = 8.0f, lane_th_ = 0, lane_y0_ = 0, lane_x0_ = 0;
  int target_ = -1;
  bool single_pick_ = false;
  Vec3 target_p_;
  std::vector<MapWeed> weeds_;
  std::vector<std::pair<float, float>> rice_;   // odometry frame
  int next_id_ = 1, pulled_ = 0, failed_ = 0, missed_ = 0, empty_ = 0, near_rice_ = 0, link_lost_ = 0;
  bool link_ok_ = true;
  float pull_base_ = 0, pull_peak_ = 0, last_pull_n_ = 0;   // tool load at the start / peak of the pull (N)
  std::string fault_, last_event_;
  // pose history for time-stamped detections (1 s at 100 Hz)
  struct Stamp { double t; Pose2 p; };
  Stamp hist_[100];
  int hist_n_ = 0, hist_i_ = 0;
  HalInputs last_in_;
  LowPass acc_f_[3] = {LowPass(0.2f), LowPass(0.2f), LowPass(0.2f)};
  float tilt_t_ = 0;
};

}  // namespace weeder

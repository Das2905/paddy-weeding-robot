#include "robot.h"
#include <algorithm>
#include <cmath>
#include "config.h"

namespace weeder {
using namespace cfg;

namespace {
// above the basket (right side of the platform), gripper vertical. Also the parking ("carry") pose: there the
// whole arm is behind the camera and out of its view (checked by projecting the arm into the image).
const Vec3 BASKET_P = {0.09f, -0.14f, 0.56f};
const Joints CARRY = {-2.391f, -1.512f, -0.279f, 1.912f};   // = inverse(BASKET_P)
const char* MODE_NAME[] = {"idle", "manual", "auto", "fault"};
const char* PHASE_NAME[] = {"-", "drive", "stopping", "settle", "weeding", "verify", "carry", "done"};
const char* CYCLE_NAME[] = {"-", "pregrasp", "descend", "close", "pull", "to_basket", "release"};
}  // namespace

// --------------------------------------------------------------------------------------------- pose history
Pose2 Robot::pose_at(double ts) const {
  if (hist_n_ == 0) return drive_.odom();
  // newest first
  for (int k = 0; k < hist_n_; ++k) {
    int i = (hist_i_ - 1 - k + 100) % 100;
    if (hist_[i].t <= ts) {
      int j = (i + 1) % 100;
      if (k == 0) return hist_[i].p;
      double f = (ts - hist_[i].t) / std::max(1e-6, hist_[j].t - hist_[i].t);
      Pose2 a = hist_[i].p, b = hist_[j].p;
      return {float(a.x + f * (b.x - a.x)), float(a.y + f * (b.y - a.y)), float(a.th + f * wrap_pi(b.th - a.th))};
    }
  }
  return hist_[(hist_i_ - hist_n_ + 100) % 100].p;   // older than the history: oldest
}

Vec3 Robot::to_robot(float x, float y) const {
  const Pose2& o = drive_.odom();
  float dx = x - o.x, dy = y - o.y, c = std::cos(o.th), s = std::sin(o.th);
  return {c * dx + s * dy, -s * dx + c * dy, GROUND_Z};
}

bool Robot::reachable(const Vec3& p) const {
  if (p.x < WORK_X_MIN || p.x > WORK_X_MAX || std::fabs(p.y) > WORK_Y) return false;
  if (std::fabs(p.y) > WHEEL_CLEAR_Y && p.x < WHEEL_CLEAR_X) return false;   // fingers would hit the front wheel
  if (std::hypot(p.x - YAW_X, p.y) > REACH_R) return false;
  Joints q;
  return inverse({p.x, p.y, GROUND_Z + GRASP_DZ}, q) && inverse({p.x, p.y, GROUND_Z + LIFT_DZ}, q);
}

// --------------------------------------------------------------------------------------------- detections
void Robot::add_detection(double ts, int cls, float conf, float u, float v, bool still) {
  Vec3 g;
  if (!pixel_to_ground(u, v, GROUND_Z, g)) return;
  Pose2 p = pose_at(ts);
  float c = std::cos(p.th), s = std::sin(p.th);
  float x = p.x + c * g.x - s * g.y, y = p.y + s * g.x + c * g.y;
  if (cls == 0) {   // rice hill
    for (auto& r : rice_)
      if (std::hypot(r.first - x, r.second - y) < MATCH_R) { r.first += 0.2f * (x - r.first); r.second += 0.2f * (y - r.second); return; }
    rice_.push_back({x, y});
    return;
  }
  // an empty grasp means the map position was off: a weed seen again nearby is the same weed, at its new position
  MapWeed* best = nullptr;
  float bd = 1e9f;
  for (auto& w : weeds_) {
    float d = std::hypot(w.x - x, w.y - y);
    float r = w.state == MapWeed::EMPTY ? EMPTY_MATCH_R : MATCH_R;
    if (d < r && d < bd) { bd = d; best = &w; }
  }
  if (!best) {
    MapWeed w;
    w.id = next_id_++; w.x = x; w.y = y; w.hits = 1; w.cls = cls; w.conf = conf; w.last_still = still;
    weeds_.push_back(w);
    return;
  }
  // standing still, every frame shows the same view: a run of still frames counts as one hit (but refines the position)
  bool new_view = !(still && best->last_still);
  best->last_still = still;
  // running mean; detections taken while the robot stands still carry no motion/latency error: weigh them more
  // (a pulled weed keeps the position it was pulled at: detections near an empty hole must not drag it elsewhere)
  float k = still ? 0.5f : 1.0f / (best->hits + 1);
  if (best->state != MapWeed::DONE) { best->x += k * (x - best->x); best->y += k * (y - best->y); }
  best->conf = std::max(best->conf, conf);
  if (best->state == MapWeed::DONE || best->state == MapWeed::FAILED || best->state == MapWeed::EMPTY) {
    best->hits_after++; best->conf_after = std::max(best->conf_after, conf);   // every frame: retry check
  }
  if (!new_view) return;
  best->hits++;
  if (best->state == MapWeed::SEEN && best->hits >= CONFIRM_HITS && best->conf >= CONFIRM_CONF) best->state = MapWeed::CONFIRMED;
}

// --------------------------------------------------------------------------------------------- messages
void Robot::on_message(const std::string& text, std::vector<std::string>& replies) {
  Json m;
  if (!Json::parse(text.c_str(), m) || m.type != Json::OBJ) return;
  last_msg_t_ = t_;
  if (!link_ok_) { link_ok_ = true; last_event_ = "link restored"; }
  std::string ty = m.string("t");
  if (ty == "ping") {
    replies.push_back(JsonWriter().begin().str("t", "pong").num("id", m.number("id"), 0).num("ts", t_, 3).end());
  } else if (ty == "stop") {
    stop_all("stop pressed");
  } else if (ty == "mode") {
    std::string md = m.string("m");
    if (mode_ == FAULT && md != "reset") return;
    if (md == "manual" || md == "reset") {
      mode_ = MANUAL; phase_ = P_NONE; cycle_ = C_NONE; fault_.clear(); drive_.command(0, 0);
      arm_.move_joints(CARRY, 0.8f);
    } else if (md == "auto") {
      mode_ = AUTO; phase_ = P_CARRY; phase_t_ = t_;
      lane_len_ = (float)m.number("length", 8.0);
      lane_th_ = drive_.odom().th; lane_x0_ = drive_.odom().x; lane_y0_ = drive_.odom().y;
      arm_.grip(false); arm_.move_joints(CARRY, 0.8f);
      last_event_ = "auto row started";
    }
  } else if (ty == "drive") {
    if (mode_ == MANUAL && cycle_ == C_NONE) {
      man_v_ = (float)m.number("v"); man_w_ = (float)m.number("w"); last_drive_t_ = t_;
    }
  } else if (ty == "det") {
    const Json* boxes = m.get("boxes");
    double ts = m.number("ts", t_ * 1e6) * 1e-6;
    bool still = drive_.stopped();
    if (boxes && boxes->type == Json::ARR)
      for (const Json& b : boxes->items) {
        if (b.type != Json::ARR || b.items.size() < 6) continue;
        int cls = (int)b.items[0].num;
        float conf = (float)b.items[1].num, x1 = (float)b.items[2].num, y1 = (float)b.items[3].num;
        float x2 = (float)b.items[4].num, y2 = (float)b.items[5].num;
        if (x1 <= 1 || y1 <= 1 || x2 >= CAM_W - 2 || y2 >= CAM_H - 2) continue;   // clipped: centre is not the stem
        add_detection(ts, cls, conf, 0.5f * (x1 + x2), y1 + BOX_GROUND_FRAC * (y2 - y1), still);
      }
  } else if (ty == "pick_px") {
    if (mode_ != MANUAL || cycle_ != C_NONE) return;
    Vec3 g;
    if (!pixel_to_ground((float)m.number("u"), (float)m.number("v"), GROUND_Z, g)) return;
    if (!reachable(g)) {
      replies.push_back(JsonWriter().begin().str("t", "info").str("msg", "not reachable: drive closer").end());
      return;
    }
    Pose2 p = pose_at(m.number("ts", t_ * 1e6) * 1e-6);
    MapWeed w;
    w.id = next_id_++;
    w.x = p.x + std::cos(p.th) * g.x - std::sin(p.th) * g.y;
    w.y = p.y + std::sin(p.th) * g.x + std::cos(p.th) * g.y;
    w.state = MapWeed::CONFIRMED; w.hits = CONFIRM_HITS;
    weeds_.push_back(w);
    single_pick_ = true; man_v_ = man_w_ = 0; drive_.command(0, 0);
    start_cycle((int)weeds_.size() - 1);
  } else if (ty == "grip") {
    if (cycle_ == C_NONE) arm_.grip(m.boolean("closed"));
  } else if (ty == "arm") {
    if (cycle_ != C_NONE || mode_ == AUTO) return;
    std::string pose = m.string("pose");
    if (pose == "carry") arm_.move_joints(CARRY, 0.8f);
    else if (pose == "ready") arm_.move_to({0.50f, 0.0f, GROUND_Z + PREGRASP_DZ});
  } else if (ty == "jog") {
    if (cycle_ != C_NONE || mode_ != MANUAL) return;
    Vec3 p = arm_.tool_ref();
    p.x += (float)m.number("x"); p.y += (float)m.number("y"); p.z += (float)m.number("z");
    arm_.move_line(p, 0.1f);
  }
}

void Robot::stop_all(const char* why) {
  drive_.command(0, 0); man_v_ = man_w_ = 0;
  arm_.hold();
  if (mode_ != FAULT) mode_ = IDLE;
  phase_ = P_NONE; cycle_ = C_NONE; target_ = -1; single_pick_ = false;
  last_event_ = why;
}

// --------------------------------------------------------------------------------------------- weeding cycle
void Robot::start_cycle(int i) {
  target_ = i;
  Vec3 r = to_robot(weeds_[i].x, weeds_[i].y);
  target_p_ = r;
  weeds_[i].attempts++; weeds_[i].hits_after = 0; weeds_[i].conf_after = 0;
  arm_.grip(false);
  if (!arm_.move_to({r.x, r.y, GROUND_Z + PREGRASP_DZ})) { weeds_[i].state = MapWeed::FAILED; failed_++; target_ = -1; cycle_ = C_NONE; return; }
  cycle_ = C_PREGRASP; cycle_t_ = t_;
  if (mode_ == AUTO) phase_ = P_CYCLE;
}

void Robot::cycle_step(float) {
  if (cycle_ == C_NONE) return;
  double dt = t_ - cycle_t_;
  auto go = [&](Cycle c) { cycle_ = c; cycle_t_ = t_; };
  MapWeed& w = weeds_[target_];
  switch (cycle_) {
    case C_PREGRASP:
      if (!arm_.busy()) { arm_.move_line({target_p_.x, target_p_.y, GROUND_Z + GRASP_DZ}, MOVE_SPEED * 0.6f); go(C_DESCEND); }
      break;
    case C_DESCEND:
      if (!arm_.busy()) { arm_.grip(true); go(C_CLOSE); }
      break;
    case C_CLOSE:
      if (dt > 0.45) {
        arm_.move_line({target_p_.x, target_p_.y, GROUND_Z + LIFT_DZ}, PULL_SPEED); go(C_PULL);
        pull_base_ = arm_.load(); pull_peak_ = 0;
      }
      break;
    case C_PULL:
      pull_peak_ = std::fmax(pull_peak_, arm_.load() - pull_base_);
      if (arm_.stall_time() > 2.0f) {         // cannot pull it out: let go, mark failed
        arm_.grip(false); arm_.hold(); w.state = MapWeed::FAILED; failed_++; last_event_ = "pull stalled";
        arm_.move_joints(CARRY, 0.8f); cycle_ = C_NONE; target_ = -1;
        if (mode_ == AUTO) { phase_ = P_CARRY; phase_t_ = t_; }
        break;
      }
      if (!arm_.busy()) {
        last_pull_n_ = pull_peak_;
        if (pull_peak_ < PULL_LOAD_MIN) {      // nothing resisted the pull: the gripper closed on mud or water
          arm_.grip(false); w.state = MapWeed::EMPTY; empty_++; last_event_ = "empty grasp";
          if (w.pulled_before) { w.state = MapWeed::DONE; pulled_++; w.pulled_before = false; last_event_ = "empty grasp: already pulled"; }
          cycle_ = C_NONE; target_ = -1;
          if (single_pick_) { single_pick_ = false; arm_.move_joints(CARRY, 0.8f); break; }
          if (!next_target()) { arm_.move_joints(CARRY, 0.8f); phase_ = P_CARRY; phase_t_ = t_; }
          break;
        }
        arm_.move_to(BASKET_P); go(C_BASKET);
      }
      break;
    case C_BASKET:
      if (!arm_.busy()) { arm_.grip(false); go(C_RELEASE); }
      break;
    case C_RELEASE:
      if (dt > 0.4) {
        w.state = MapWeed::DONE; pulled_++; last_event_ = "weed pulled";
        cycle_ = C_NONE; target_ = -1;
        if (single_pick_) { single_pick_ = false; arm_.move_joints(CARRY, 0.8f); break; }
        if (!next_target()) {
          arm_.move_joints(CARRY, 0.8f);
          phase_ = P_CARRY; phase_t_ = t_;
        }
      }
      break;
    default: break;
  }
}

bool Robot::next_target() {
  // nearest reachable confirmed weed to the basket side first (short arm paths), skipping those next to rice
  int best = -1;
  float bd = 1e9f;
  for (size_t i = 0; i < weeds_.size(); ++i) {
    MapWeed& w = weeds_[i];
    if (w.state != MapWeed::CONFIRMED) continue;
    Vec3 r = to_robot(w.x, w.y);
    if (!reachable(r)) continue;
    bool near = false;
    for (auto& rc : rice_)
      if (std::hypot(rc.first - w.x, rc.second - w.y) < RICE_CLEAR) near = true;
    if (near) { w.state = MapWeed::NEAR_RICE; near_rice_++; continue; }
    float d = std::hypot(r.x - BASKET_P.x, r.y - BASKET_P.y);
    if (d < bd) { bd = d; best = (int)i; }
  }
  if (best < 0) return false;
  start_cycle(best);
  return true;
}

// --------------------------------------------------------------------------------------------- auto row
void Robot::auto_step(float dt) {
  (void)dt;
  const Pose2& o = drive_.odom();
  double pt = t_ - phase_t_;
  switch (phase_) {
    case P_CARRY:           // wait for the arm to fold away, then drive
      drive_.command(0, 0);
      if (!arm_.busy()) { phase_ = P_VERIFY; phase_t_ = t_; }
      break;
    case P_VERIFY:          // standing still with a clear view: anything we pulled must not reappear
      drive_.command(0, 0);
      if (pt > 1.0) {
        for (auto& w : weeds_)
          // a pulled weed (its pull felt a root) is retried only on confident detections: weak ones near the hole are ghosts
          if (((w.state == MapWeed::DONE && w.conf_after >= CONFIRM_CONF) || w.state == MapWeed::EMPTY) && w.hits_after >= CONFIRM_HITS) {
            Vec3 r = to_robot(w.x, w.y);
            // an empty grasp costs little and the pull load catches it: such weeds get a third attempt
            if (reachable(r) && w.attempts < (w.state == MapWeed::EMPTY ? 3 : 2)) {
              if (w.state == MapWeed::DONE) { pulled_--; w.pulled_before = true; }
              w.state = MapWeed::CONFIRMED; last_event_ = "weed still there: retry";
            }
          }
        if (next_target()) break;
        phase_ = P_DRIVE; phase_t_ = t_;
      }
      break;
    case P_DRIVE: {
      // along the lane: heading hold + lateral correction from odometry
      float c = std::cos(lane_th_), s = std::sin(lane_th_);
      float along = c * (o.x - lane_x0_) + s * (o.y - lane_y0_);
      float lat = -s * (o.x - lane_x0_) + c * (o.y - lane_y0_);
      float w = 1.8f * wrap_pi(lane_th_ - o.th) - 2.5f * lat;
      drive_.command(AUTO_V, clampf(w, -0.3f, 0.3f));
      if (along >= lane_len_) { drive_.command(0, 0); phase_ = P_DONE; last_event_ = "end of row"; break; }
      bool stop = false;
      for (auto& wd : weeds_) {
        if (wd.state != MapWeed::CONFIRMED) continue;
        Vec3 r = to_robot(wd.x, wd.y);
        // beside the front wheels the arm may only grasp from WHEEL_CLEAR_X on (see reachable)
        float x_min = std::fabs(r.y) > WHEEL_CLEAR_Y ? WHEEL_CLEAR_X : WORK_X_MIN;
        if (r.x < x_min - 0.04f && std::fabs(r.y) <= WORK_Y) { wd.state = MapWeed::MISSED; missed_++; continue; }
        if (r.x <= STOP_X && reachable(r)) stop = true;   // only for a weed the arm can take now (else: stop-go loop)
      }
      if (stop) { drive_.command(0, 0); phase_ = P_STOPPING; phase_t_ = t_; }
      break;
    }
    case P_STOPPING:
      drive_.command(0, 0);
      if (drive_.stopped() && pt > 0.3) { phase_ = P_SETTLE; phase_t_ = t_; }
      break;
    case P_SETTLE:          // a few still frames refine the positions (no motion blur, no latency error)
      drive_.command(0, 0);
      if (pt > 0.8) {
        if (!next_target()) { phase_ = P_DRIVE; phase_t_ = t_; }
      }
      break;
    case P_CYCLE:
      drive_.command(0, 0);
      break;
    case P_DONE:
      drive_.command(0, 0);
      break;
    default: break;
  }
}

// --------------------------------------------------------------------------------------------- step
void Robot::step(const HalInputs& in, HalOutputs& out) {
  float dt = DT;
  if (last_in_.t_us && in.t_us > last_in_.t_us) dt = clampf((in.t_us - last_in_.t_us) * 1e-6f, 0.001f, 0.05f);
  t_ = in.t_us * 1e-6;
  last_in_ = in;
  // safety: tilt (IMU) and battery
  // tilt from the low-passed accelerometer; must persist 1 s (bumps and the landing at start-up are not a tilt)
  float a[3];
  for (int i = 0; i < 3; ++i) a[i] = acc_f_[i].update(in.acc[i], dt);
  float an = std::sqrt(a[0] * a[0] + a[1] * a[1] + a[2] * a[2]);
  float tilt = std::acos(clampf(a[2] / std::max(1.f, an), -1.f, 1.f));
  tilt_t_ = tilt > 0.45f ? tilt_t_ + dt : 0;
  if (tilt_t_ > 1.0f && mode_ != FAULT) { fault_ = "tilt"; stop_all("fault: robot tilted"); mode_ = FAULT; }
  if (in.vbat < 10.0f && mode_ == AUTO) { stop_all("battery low"); }
  // link watchdog
  if (t_ - last_msg_t_ > LINK_TIMEOUT && link_ok_ && last_msg_t_ > 0) { link_ok_ = false; link_lost_++; last_event_ = "link lost"; }
  if (mode_ == MANUAL) {
    bool fresh = t_ - last_drive_t_ < DRIVE_TIMEOUT;
    if (cycle_ == C_NONE) drive_.command(fresh ? man_v_ : 0, fresh ? man_w_ : 0);
    else drive_.command(0, 0);
  } else if (mode_ == AUTO) {
    if (!link_ok_ && cycle_ == C_NONE) drive_.command(0, 0);     // pause the row until the phone is back
    else auto_step(dt);
  } else {
    drive_.command(0, 0);
  }
  cycle_step(dt);
  drive_.step(in, dt, out);
  arm_.step(in, dt, out);
  hist_[hist_i_] = {t_, drive_.odom()};
  hist_i_ = (hist_i_ + 1) % 100;
  hist_n_ = std::min(hist_n_ + 1, 100);
}

bool Robot::telemetry_due() {
  if (t_ + 1e-9 < next_tel_) return false;
  next_tel_ = t_ + TELEMETRY_DT;
  return true;
}

std::string Robot::telemetry() const {
  const Pose2& o = drive_.odom();
  float odom[3] = {o.x, o.y, o.th};
  float q[4], qr[4];
  for (int i = 0; i < 4; ++i) { q[i] = arm_.q()[i]; qr[i] = arm_.qref()[i]; }
  int seen = 0, conf = 0;
  for (auto& w : weeds_) { if (w.state == MapWeed::SEEN) seen++; if (w.state == MapWeed::CONFIRMED) conf++; }
  std::string map = "[";
  for (size_t i = 0; i < weeds_.size(); ++i) {
    const MapWeed& w = weeds_[i];
    if (w.state == MapWeed::SEEN) continue;
    if (map.size() > 1) map += ",";
    map += "[" + fmt_num(w.x, 3) + "," + fmt_num(w.y, 3) + "," + std::to_string((int)w.state) + "]";
  }
  map += "]";
  Vec3 tool = arm_.tool();
  float tl[3] = {tool.x, tool.y, tool.z};
  JsonWriter j;
  j.begin().str("t", "tel").num("ts", t_, 3).str("mode", MODE_NAME[mode_]).str("phase", PHASE_NAME[phase_])
      .str("cycle", CYCLE_NAME[cycle_]).num("v", drive_.v(), 3).num("w", drive_.w(), 3)
      .num("v_ref", drive_.v_ref(), 3).arr("odom", odom, 3, 3).arr("wheel", drive_.wheel_speed(), 4, 2)
      .arr("wheel_ref", drive_.wheel_ref(), 4, 2).arr("wheel_duty", drive_.duty(), 4, 2)
      .arr("q", q, 4, 3).arr("q_ref", qr, 4, 3).arr("arm_duty", arm_.duty(), 4, 2).arr("tool", tl, 3, 3)
      .boolean("grip", arm_.grip_closed()).num("vbat", last_in_.vbat, 2).boolean("link", link_ok_)
      .integer("link_lost", link_lost_).integer("pulled", pulled_).integer("failed", failed_).integer("missed", missed_).integer("empty", empty_)
      .num("pull_n", last_pull_n_, 2)
      .integer("near_rice", near_rice_).integer("seen", seen).integer("confirmed", conf).raw("map", map)
      .str("event", last_event_.c_str()).str("fault", fault_.c_str());
  return j.end();
}

}  // namespace weeder

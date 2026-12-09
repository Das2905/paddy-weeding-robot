// Robot constants. Geometry from the CAD (new_rice_weeding_robot.step), drives from the engineering report
// (JGB37-520 1:168, DS51150 / DS5180 / MG996R); controller gains tuned in simulation (tools/tune_pid.py).
#pragma once
#include <cmath>

namespace weeder {
namespace cfg {

constexpr float PI = 3.14159265358979f;
constexpr float DT = 0.010f;                  // control period (s), 100 Hz

// ---------------------------------------------------------------- drive
constexpr float WHEEL_R = 0.165f;             // effective radius of the lugged wheel in mud: 150 mm + half lug (m)
constexpr float TRACK = 0.508f;               // wheel centre distance left-right (m)
constexpr float SKID_FACTOR = 1.10f;          // effective track / geometric track of skid steering in mud (sim-identified)
constexpr int ENC_CPR = 11 * 4 * 168;         // 7392 counts per wheel revolution
constexpr float WHEEL_W0 = 25.0f * 2 * PI / 60;   // no-load speed at 12 V (rad/s)
constexpr float V_MAX = 0.30f;                // m/s (report 02: drive at 0.3 m/s)
constexpr float ACC_MAX = 0.5f;               // m/s^2: 0.6 s ramp to 0.3 m/s (report 02 revision)
constexpr float W_MAX = 0.35f;                // rad/s: a pivot in mud needs full motor torque (sim: 0.34 rad/s at stall)
constexpr float WACC_MAX = 1.6f;              // rad/s^2
constexpr float WHEEL_KP = 0.50f, WHEEL_KI = 3.0f, WHEEL_KD = 0.0f;   // duty per rad/s error
constexpr float WHEEL_SPEED_TAU = 0.03f;      // speed estimate low-pass (s)

// ---------------------------------------------------------------- arm (joint order: yaw, shoulder, elbow, wrist)
constexpr int NJ = 4;
constexpr int AS5600_OFFSET[NJ] = {1013, 2290, 517, 3402};     // raw counts at joint angle 0 (calibration)
constexpr float Q_MIN[NJ] = {-2.80f, -1.60f, -2.50f, -2.10f};  // inside the mechanical limits
constexpr float Q_MAX[NJ] = {2.80f, 1.10f, 1.60f, 2.10f};
constexpr float STALL[NJ] = {1.08f, 16.19f, 9.61f, 1.08f};      // N m
constexpr float W0[NJ] = {7.48f, 6.16f, 5.24f, 7.48f};          // no-load rad/s
constexpr float VMAX[NJ] = {1.6f, 1.8f, 2.0f, 3.0f};            // trajectory limits (rad/s)
constexpr float AMAX[NJ] = {3.0f, 4.5f, 5.0f, 8.0f};            // rad/s^2
constexpr float KP[NJ] = {6.0f, 3.0f, 2.2f, 3.0f};              // duty per rad
constexpr float KI[NJ] = {2.0f, 4.0f, 4.0f, 6.0f};
constexpr float KD[NJ] = {0.25f, 0.12f, 0.06f, 0.01f};          // duty per rad/s
constexpr float I_LIM = 0.25f;                                   // integrator clamp (duty)

// arm geometry (m), in the arm plane after yaw; r forward from the yaw axis, z up from the shoulder pin
constexpr float YAW_X = 0.240f;               // yaw axis position in the robot frame
constexpr float SHOULDER_Z = 0.3646f;         // shoulder pin height
constexpr float L1R = 0.1997f, L1Z = 0.0649f; // shoulder -> elbow
constexpr float L2R = 0.0927f, L2Z = -0.2853f;// elbow -> wrist
constexpr float L3R = 0.0194f, L3Z = -0.1594f;// wrist -> grasp point (between the finger tips)
// masses (kg) and centres (m, in the link's own zero-pose frame) for gravity feed-forward (CAD + report masses)
constexpr float M1 = 0.328f, C1R = 0.1640f, C1Z = 0.0533f;   // upper arm + elbow pin + elbow servo
constexpr float M2 = 0.238f, C2R = 0.0657f, C2Z = -0.2022f;  // forearm + wrist pin + wrist servo
constexpr float M3 = 0.1905f, C3R = 0.0093f, C3Z = -0.0661f; // wrist + roll servo + palm + fingers
constexpr float G = 9.81f;

// gripper / roll hobby servos
constexpr int GRIP_OPEN_US = 1000, GRIP_CLOSED_US = 2000, ROLL_CENTER_US = 1500;

// ---------------------------------------------------------------- camera (mast), robot frame
constexpr int CAM_W = 640, CAM_H = 480;
constexpr float CAM_HFOV = 1.15f;
constexpr float CAM_X = 0.2456f, CAM_Y = 0.13f, CAM_Z = 0.5316f;
constexpr float CAM_ROLL = 0.0f, CAM_PITCH = 0.815f, CAM_YAW = -0.255f;
constexpr float GROUND_Z = 0.015f;            // mud surface in the robot frame (wheels sink to the effective radius)
constexpr float BOX_GROUND_FRAC = 0.50f;      // boxes are centred on the stem base (see task/detector.py)

// ---------------------------------------------------------------- weeding
constexpr float WORK_X_MIN = 0.42f, WORK_X_MAX = 0.64f, WORK_Y = 0.25f, REACH_R = 0.44f;  // WORK_Y: the whole strip
                                              // between the wheels (wheel centres at +-0.254 m)
constexpr float WHEEL_CLEAR_X = 0.48f, WHEEL_CLEAR_Y = 0.19f;   // front wheels + lugs reach x = 0.44 m: grasps outside
                                              // |y| = 0.19 m stay ahead of x = 0.48 m (finger half-width 0.03 m + margin)
constexpr float STOP_X = 0.56f;               // stop when the nearest target reaches this x (robot frame)
constexpr float PREGRASP_DZ = 0.12f, GRASP_DZ = -0.015f, LIFT_DZ = 0.20f;
constexpr float PULL_SPEED = 0.05f;           // m/s while pulling out
constexpr float MOVE_SPEED = 0.25f;           // m/s for straight-line moves
constexpr float RICE_CLEAR = 0.045f;          // do not grasp within this distance of a rice detection
constexpr float MATCH_R = 0.05f;              // detections closer than this are the same weed
constexpr float EMPTY_MATCH_R = 0.10f;        // ... and after an empty grasp there (the position was off)
constexpr int CONFIRM_HITS = 3;               // a weed is picked only after 3 hits from different views ...
constexpr float PULL_LOAD_MIN = 1.5f;         // N: a pull that felt less extra load than this held no weed
constexpr float CONFIRM_CONF = 0.5f;          // ... and at least one detection this confident (Sim: fewer empty grasps)
constexpr float AUTO_V = 0.15f;               // m/s along the row in auto mode

// ---------------------------------------------------------------- link (phone)
constexpr float DRIVE_TIMEOUT = 0.30f;        // s without a drive command in manual mode -> ramp to stop
constexpr float LINK_TIMEOUT = 1.00f;         // s without any message -> pause auto mode
constexpr float TELEMETRY_DT = 0.10f;

}  // namespace cfg
}  // namespace weeder

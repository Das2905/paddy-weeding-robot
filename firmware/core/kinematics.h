// Arm kinematics (yaw + three pitch joints, from the CAD pins), gravity feed-forward and camera geometry.
// Joint signs follow the CAD/simulation: yaw about +z (positive turns the arm to the left), pitch joints about +y
// (positive pitches the arm down). Robot frame: x forward, y left, z up, origin at the CAD origin (tyre bottom).
#pragma once
#include <array>

namespace weeder {

using Joints = std::array<float, 4>;   // yaw, shoulder, elbow, wrist
struct Vec3 { float x = 0, y = 0, z = 0; };

// grasp point (between the finger tips) in the robot frame
Vec3 forward(const Joints& q);
// grasp point at p with the gripper vertical (fingers down); elbow-up solution. false if out of reach / limits.
bool inverse(const Vec3& p, Joints& q);
// motor torque (N m) on shoulder, elbow, wrist that holds the arm against gravity in pose q (yaw: 0)
Joints gravity_torque(const Joints& q);
bool within_limits(const Joints& q);

// pixel (u, v) -> point on the ground plane z = ground_z in the robot frame. false if the ray misses the ground.
bool pixel_to_ground(float u, float v, float ground_z, Vec3& out);
// robot-frame point -> pixel. false if behind the camera.
bool ground_to_pixel(const Vec3& p, float& u, float& v);

}  // namespace weeder

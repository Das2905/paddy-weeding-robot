// Hardware abstraction: what the control core reads from and writes to the hardware each control period.
// platform/esp32 fills these from the real peripherals; platform/sitl from the simulator's UDP packets.
// The SITL wire format (WSEN / WACT packets) must match sim/hardware.py.
#pragma once
#include <cstdint>

namespace weeder {

struct HalInputs {
  uint64_t t_us = 0;            // monotonic time (sim time in SITL)
  int32_t enc[4] = {0, 0, 0, 0};    // wheel encoder counts: fl, fr, rl, rr (7392 per wheel revolution)
  uint16_t as5600[4] = {0, 0, 0, 0}; // arm pin encoders: yaw, shoulder, elbow, wrist (12 bit)
  float acc[3] = {0, 0, 9.81f};      // IMU, body frame (m/s^2)
  float gyro[3] = {0, 0, 0};         // IMU, body frame (rad/s)
  float vbat = 12.6f;                // battery voltage (V)
};

struct HalOutputs {
  float wheel_duty[4] = {0, 0, 0, 0};  // -1..1, H-bridge PWM, fl fr rl rr
  float arm_duty[4] = {0, 0, 0, 0};    // -1..1: yaw, shoulder, elbow, wrist
  uint16_t roll_us = 1500;              // hobby servo pulse width
  uint16_t grip_us = 1000;
};

#pragma pack(push, 1)
struct WireSensors {        // "WSEN"
  char magic[4];
  uint32_t seq;
  uint64_t t_us;
  int32_t enc[4];
  uint16_t as5600[4];
  float acc[3];
  float gyro[3];
  float vbat;
  uint32_t flags;
};
struct WireActuators {      // "WACT"
  char magic[4];
  uint32_t seq;
  int16_t wheel[4];         // duty x 1000
  int16_t arm[4];
  uint16_t servo_us[2];     // roll, grip
};
#pragma pack(pop)
static_assert(sizeof(WireSensors) == 72, "WireSensors layout");
static_assert(sizeof(WireActuators) == 28, "WireActuators layout");

}  // namespace weeder

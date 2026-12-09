// Pin map and wiring constants of the ESP32 build (ESP32-WROOM-32 DevKit).
#pragma once
#include <Arduino.h>

// wheel H-bridges (DRV8871: IN1, IN2), order fl, fr, rl, rr
static const int WHEEL_PINS[4][2] = {{25, 26}, {27, 14}, {16, 17}, {32, 33}};
static const float WHEEL_SIGN[4] = {1, -1, 1, -1};      // right-side motors are mounted mirrored
static const int PWM_FREQ = 20000, PWM_BITS = 10;       // above hearing; 10 bit at 20 kHz

// wheel encoders (A, B), quadrature via PCNT; GPIO 34-39 are inputs only (external pull-ups on the encoder board)
static const int ENC_PINS[4][2] = {{35, 36}, {39, 4}, {13, 23}, {15, 5}};
static const int ENC_SIGN[4] = {1, -1, 1, -1};

// arm motor H-bridges on the PCA9685 (IN1, IN2 channels): yaw, shoulder, elbow, wrist
static const int ARM_CH[4][2] = {{0, 1}, {2, 3}, {4, 5}, {6, 7}};
static const float ARM_SIGN[4] = {1, 1, 1, 1};

// hobby servos
static const int PIN_SERVO_ROLL = 18, PIN_SERVO_GRIP = 19;

// I2C: TCA9548A mux (AS5600 yaw, shoulder, elbow, wrist on channels 0-3), MPU6050, PCA9685
static const int PIN_SDA = 21, PIN_SCL = 22;
static const uint8_t TCA9548A_ADDR = 0x70, AS5600_ADDR = 0x36, MPU6050_ADDR = 0x68, PCA9685_ADDR = 0x40;

// battery: 3S pack through a 100k / 22k divider
static const int PIN_VBAT = 34;
static const float VBAT_DIVIDER = (100.0f + 22.0f) / 22.0f;

static const char* AP_SSID = "PaddyWeeder";
static const char* AP_PASS = "weed-the-paddy";          // change before use

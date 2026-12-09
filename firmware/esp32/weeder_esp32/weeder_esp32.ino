// ESP32 build of the weeding robot firmware (Arduino core 3.x for ESP32-WROOM-32).
// The control core (firmware/core) is the same code that runs against the simulator; this file only connects it
// to the real hardware and to the phone. tools/esp32_build.sh copies the core next to this sketch and compiles it.
//
// Hardware (see pins.h): 4 x JGB37-520 gearmotors with Hall encoders on DRV8871 H-bridges (ESP32 LEDC PWM),
// 4 arm motors (servo motor + gear train, internal board removed) on DRV8871s driven by a PCA9685, 4 x AS5600 on a
// TCA9548A I2C mux, MPU6050, roll + gripper hobby servos (LEDC 50 Hz), battery divider on an ADC pin.
// Wi-Fi access point "PaddyWeeder"; the phone app connects to ws://192.168.4.1/ws.
//
// Status: compile-checked only (tools/esp32_build.sh); not run on hardware in this project.
#include <Arduino.h>
#include <WiFi.h>
#include <Wire.h>
#include <AsyncTCP.h>
#include <ESPAsyncWebServer.h>
#include <LittleFS.h>
#include <ESP32Encoder.h>
#include <Adafruit_PWMServoDriver.h>
#include <deque>
#include <mutex>
#include <string>
#include "pins.h"
#include "robot.h"

using namespace weeder;

static Robot robot;
static ESP32Encoder enc[4];
static Adafruit_PWMServoDriver pca(PCA9685_ADDR);
static AsyncWebServer server(80);
static AsyncWebSocket ws("/ws");
static std::mutex rx_mtx;
static std::deque<std::pair<uint32_t, std::string>> rx;   // (client id, text) from the Wi-Fi task
static volatile bool imu_ok = false;

// ------------------------------------------------------------------------------------------------ sensors
static bool mux_select(uint8_t ch) {
  Wire.beginTransmission(TCA9548A_ADDR);
  Wire.write(1 << ch);
  return Wire.endTransmission() == 0;
}

static uint16_t as5600_read(uint8_t ch, uint16_t last) {
  if (!mux_select(ch)) return last;
  Wire.beginTransmission(AS5600_ADDR);
  Wire.write(0x0C);                                // RAW ANGLE (12 bit)
  if (Wire.endTransmission(false) != 0 || Wire.requestFrom((int)AS5600_ADDR, 2) != 2) return last;
  uint16_t hi = Wire.read(), lo = Wire.read();
  return ((hi << 8) | lo) & 0x0FFF;
}

static void mpu_init() {
  Wire.beginTransmission(MPU6050_ADDR); Wire.write(0x6B); Wire.write(0x00); imu_ok = Wire.endTransmission() == 0;   // wake
  Wire.beginTransmission(MPU6050_ADDR); Wire.write(0x1B); Wire.write(0x08); Wire.endTransmission();               // gyro +-500 dps
  Wire.beginTransmission(MPU6050_ADDR); Wire.write(0x1C); Wire.write(0x08); Wire.endTransmission();               // acc +-4 g
}

static void mpu_read(float acc[3], float gyro[3]) {
  Wire.beginTransmission(MPU6050_ADDR);
  Wire.write(0x3B);
  if (Wire.endTransmission(false) != 0 || Wire.requestFrom((int)MPU6050_ADDR, 14) != 14) return;
  int16_t v[7];
  for (int i = 0; i < 7; ++i) { int16_t hi = Wire.read(); v[i] = (hi << 8) | Wire.read(); }
  // board mounted x forward, y left, z up
  for (int i = 0; i < 3; ++i) acc[i] = v[i] / 8192.0f * 9.80665f;
  for (int i = 0; i < 3; ++i) gyro[i] = v[4 + i] / 65.5f * DEG_TO_RAD;
}

// ------------------------------------------------------------------------------------------------ actuators
static void hbridge_ledc(int pin_a, int pin_b, float duty) {     // DRV8871: PWM on one input, the other low
  uint32_t d = (uint32_t)(fabsf(duty) * ((1 << PWM_BITS) - 1));
  if (duty >= 0) { ledcWrite(pin_a, d); ledcWrite(pin_b, 0); }
  else { ledcWrite(pin_a, 0); ledcWrite(pin_b, d); }
}

static void hbridge_pca(int ch_a, int ch_b, float duty) {
  uint16_t d = (uint16_t)(fabsf(duty) * 4095);
  if (duty >= 0) { pca.setPWM(ch_a, 0, d); pca.setPWM(ch_b, 0, 0); }
  else { pca.setPWM(ch_a, 0, 0); pca.setPWM(ch_b, 0, d); }
}

static void servo_us(int pin, uint16_t us) {                     // 50 Hz, 16 bit
  ledcWrite(pin, (uint32_t)us * 65535u / 20000u);
}

// ------------------------------------------------------------------------------------------------ control task
static void control_task(void*) {
  TickType_t wake = xTaskGetTickCount();
  HalInputs in;
  uint64_t t0 = esp_timer_get_time();
  for (;;) {
    vTaskDelayUntil(&wake, pdMS_TO_TICKS(10));                     // 100 Hz
    // messages from the phone (handled here: the Robot is not thread-safe)
    std::deque<std::pair<uint32_t, std::string>> batch;
    { std::lock_guard<std::mutex> g(rx_mtx); batch.swap(rx); }
    for (auto& m : batch) {
      std::vector<std::string> replies;
      robot.on_message(m.second, replies);
      for (auto& r : replies) ws.text(m.first, r.c_str());
    }
    in.t_us = esp_timer_get_time() - t0;
    for (int i = 0; i < 4; ++i) in.enc[i] = (int32_t)enc[i].getCount() * ENC_SIGN[i];
    for (int i = 0; i < 4; ++i) in.as5600[i] = as5600_read(i, in.as5600[i]);
    if (imu_ok) mpu_read(in.acc, in.gyro);
    in.vbat = analogReadMilliVolts(PIN_VBAT) * VBAT_DIVIDER / 1000.0f;
    HalOutputs out;
    robot.step(in, out);
    for (int i = 0; i < 4; ++i) hbridge_ledc(WHEEL_PINS[i][0], WHEEL_PINS[i][1], out.wheel_duty[i] * WHEEL_SIGN[i]);
    for (int i = 0; i < 4; ++i) hbridge_pca(ARM_CH[i][0], ARM_CH[i][1], out.arm_duty[i] * ARM_SIGN[i]);
    servo_us(PIN_SERVO_ROLL, out.roll_us);
    servo_us(PIN_SERVO_GRIP, out.grip_us);
    if (robot.telemetry_due() && ws.count() > 0) ws.textAll(robot.telemetry().c_str());
  }
}

// ------------------------------------------------------------------------------------------------ setup
void setup() {
  Serial.begin(115200);
  Wire.begin(PIN_SDA, PIN_SCL, 400000);
  for (int i = 0; i < 4; ++i) {
    ledcAttach(WHEEL_PINS[i][0], PWM_FREQ, PWM_BITS);
    ledcAttach(WHEEL_PINS[i][1], PWM_FREQ, PWM_BITS);
    hbridge_ledc(WHEEL_PINS[i][0], WHEEL_PINS[i][1], 0);
  }
  ledcAttach(PIN_SERVO_ROLL, 50, 16);
  ledcAttach(PIN_SERVO_GRIP, 50, 16);
  ESP32Encoder::useInternalWeakPullResistors = puType::up;
  for (int i = 0; i < 4; ++i) enc[i].attachFullQuad(ENC_PINS[i][0], ENC_PINS[i][1]);
  pca.begin();
  pca.setPWMFreq(1500);                                             // arm H-bridges
  for (int i = 0; i < 8; ++i) pca.setPWM(i, 0, 0);
  mpu_init();
  analogSetPinAttenuation(PIN_VBAT, ADC_11db);

  WiFi.mode(WIFI_AP);
  WiFi.softAP(AP_SSID, AP_PASS);
  WiFi.setSleep(false);                                             // lower, steadier latency for the link
  ws.onEvent([](AsyncWebSocket*, AsyncWebSocketClient* c, AwsEventType type, void* arg, uint8_t* data, size_t len) {
    if (type != WS_EVT_DATA) return;
    auto* info = (AwsFrameInfo*)arg;
    if (!info->final || info->index != 0 || info->len != len || info->opcode != WS_TEXT) return;   // single-frame text only
    std::lock_guard<std::mutex> g(rx_mtx);
    if (rx.size() < 32) rx.emplace_back(c->id(), std::string((const char*)data, len));
  });
  server.addHandler(&ws);
  if (LittleFS.begin(true)) server.serveStatic("/", LittleFS, "/").setDefaultFile("index.html");
  server.begin();
  xTaskCreatePinnedToCore(control_task, "control", 12288, nullptr, configMAX_PRIORITIES - 2, nullptr, 1);
  Serial.printf("PaddyWeeder up: AP %s, ws://%s/ws\n", AP_SSID, WiFi.softAPIP().toString().c_str());
}

void loop() {
  ws.cleanupClients();
  delay(500);
}

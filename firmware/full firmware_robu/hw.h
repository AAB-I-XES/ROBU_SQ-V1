// CAN motors (MIT protocol, classic AK-series firmware) and MPU6050.
#pragma once
#include <Arduino.h>
#include <Wire.h>
#include "driver/twai.h"
#include "config.h"

struct MotorState { float pos = 0, vel = 0, tau = 0; uint32_t seen = 0; bool ok = false; };
inline MotorState motor[6];

inline uint32_t toUint(float x, float lo, float hi, int bits) {
  x = x < lo ? lo : (x > hi ? hi : x);
  return (uint32_t)((x - lo) * ((1u << bits) - 1) / (hi - lo));
}
inline float toFloat(uint32_t v, float lo, float hi, int bits) { return lo + v * (hi - lo) / ((1u << bits) - 1); }

inline void canSend(uint8_t id, const uint8_t* d) {
  twai_message_t m = {};
  m.identifier = id; m.data_length_code = 8;
  memcpy(m.data, d, 8);
  twai_transmit(&m, pdMS_TO_TICKS(1));
}
inline bool canBegin() {
  twai_general_config_t g = TWAI_GENERAL_CONFIG_DEFAULT((gpio_num_t)PIN_CAN_TX, (gpio_num_t)PIN_CAN_RX, TWAI_MODE_NORMAL);
  g.rx_queue_len = 32; g.tx_queue_len = 16;
  twai_timing_config_t t = TWAI_TIMING_CONFIG_1MBITS();
  twai_filter_config_t f = TWAI_FILTER_CONFIG_ACCEPT_ALL();
  return twai_driver_install(&g, &t, &f) == ESP_OK && twai_start() == ESP_OK;
}
inline void motorMode(int i, bool on) {
  uint8_t d[8] = {0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, (uint8_t)(on ? 0xFC : 0xFD)};
  canSend(MOTORS[i].id, d);
}
// all arguments in JOINT coordinates
inline void motorCommand(int i, float q, float kp, float kd, float tau) {
  const Motor& c = MOTORS[i];
#if !ENABLE_TORQUE
  q = 0; kp = kd = tau = 0;
#endif
  const uint32_t p = toUint(c.sign * q + c.zero, -P_MAX, P_MAX, 16), v = toUint(0, -V_MAX_M, V_MAX_M, 12),
                 k = toUint(kp, 0, KP_MAX, 12), dd = toUint(kd, 0, KD_MAX, 12),
                 t = toUint(c.sign * tau, -T_MAX, T_MAX, 12);
  const uint8_t d[8] = {uint8_t(p >> 8), uint8_t(p), uint8_t(v >> 4), uint8_t(((v & 15) << 4) | (k >> 8)),
                        uint8_t(k), uint8_t(dd >> 4), uint8_t(((dd & 15) << 4) | (t >> 8)), uint8_t(t)};
  canSend(c.id, d);
}
inline void canPoll() {
  twai_message_t m;
  while (twai_receive(&m, 0) == ESP_OK) {
    if (m.data_length_code < 6) continue;
    for (int i = 0; i < 6; i++) {
      if (m.data[0] != MOTORS[i].id) continue;
      const Motor& c = MOTORS[i];
      const uint32_t p = (m.data[1] << 8) | m.data[2], v = (m.data[3] << 4) | (m.data[4] >> 4),
                     t = ((m.data[4] & 15) << 8) | m.data[5];
      motor[i].pos = c.sign * (toFloat(p, -P_MAX, P_MAX, 16) - c.zero);
      motor[i].vel = c.sign * toFloat(v, -V_MAX_M, V_MAX_M, 12);
      motor[i].tau = c.sign * toFloat(t, -T_MAX, T_MAX, 12);
      motor[i].seen = millis(); motor[i].ok = true;
    }
  }
}

// ---- MPU6050. Mount it so chip X points FORWARD, Y LEFT, Z UP. ----
constexpr uint8_t MPU = 0x68;
inline float gyroBias[3] = {0, 0, 0};
inline void mpuWrite(uint8_t reg, uint8_t val) {
  Wire.beginTransmission(MPU); Wire.write(reg); Wire.write(val); Wire.endTransmission();
}
inline bool imuRead(float acc[3], float gyr[3]) {
  Wire.beginTransmission(MPU); Wire.write(0x3B);
  if (Wire.endTransmission(false) != 0 || Wire.requestFrom((int)MPU, 14) != 14) return false;
  int16_t r[7];
  for (int i = 0; i < 7; i++) { const int hi = Wire.read(), lo = Wire.read(); r[i] = (int16_t)((hi << 8) | lo); }
  for (int i = 0; i < 3; i++) {
    acc[i] = r[i] / 8192.f * 9.81f;                          // +-4 g
    gyr[i] = r[4 + i] / 65.5f * 0.0174533f - gyroBias[i];    // +-500 deg/s
  }
  return true;
}
inline bool imuBegin() {                                     // keep the robot STILL during this
  Wire.begin(PIN_SDA, PIN_SCL, 400000);
  Wire.setTimeOut(3);
  mpuWrite(0x6B, 0x01); mpuWrite(0x1A, 0x03); mpuWrite(0x1B, 0x08); mpuWrite(0x1C, 0x08);
  delay(200);
  float a[3], g[3], sum[3] = {0, 0, 0}, lo[3] = {9, 9, 9}, hi[3] = {-9, -9, -9};
  for (int n = 0; n < 500; n++) {
    if (!imuRead(a, g)) return false;
    for (int i = 0; i < 3; i++) { sum[i] += g[i]; lo[i] = min(lo[i], g[i]); hi[i] = max(hi[i], g[i]); }
    delay(3);
  }
  for (int i = 0; i < 3; i++) { if (hi[i] - lo[i] > 0.2f) return false; gyroBias[i] = sum[i] / 500; }
  return true;
}

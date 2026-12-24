// MPU6050. Mount it so chip X points FORWARD, Y LEFT, Z UP.
#pragma once
#include <Arduino.h>
#include <Wire.h>
#include "config.h"
#include "hal.h"

class Mpu6050 : public IImu {
 public:
  bool begin() override {                       // keep the robot STILL during this
    Wire.begin(PIN_SDA, PIN_SCL, 400000);
    Wire.setTimeOut(3);
    write(0x6B, 0x01); write(0x1A, 0x03); write(0x1B, 0x08); write(0x1C, 0x08);
    delay(200);
    ImuSample s;
    float sum[3] = {0, 0, 0}, lo[3] = {9, 9, 9}, hi[3] = {-9, -9, -9};
    for (int n = 0; n < 500; n++) {
      if (!read(s)) return false;
      for (int i = 0; i < 3; i++) { sum[i] += s.gyr[i]; lo[i] = min(lo[i], s.gyr[i]); hi[i] = max(hi[i], s.gyr[i]); }
      delay(3);
    }
    for (int i = 0; i < 3; i++) { if (hi[i] - lo[i] > 0.2f) return false; bias_[i] = sum[i] / 500; }
    return true;
  }
  bool read(ImuSample& out) override {
    Wire.beginTransmission(ADDR); Wire.write(0x3B);
    if (Wire.endTransmission(false) != 0 || Wire.requestFrom((int)ADDR, 14) != 14) return false;
    int16_t r[7];
    for (int i = 0; i < 7; i++) { const int hi = Wire.read(), lo = Wire.read(); r[i] = (int16_t)((hi << 8) | lo); }
    for (int i = 0; i < 3; i++) {
      out.acc[i] = r[i] / 8192.f * 9.81f;                          // +-4 g
      out.gyr[i] = r[4 + i] / 65.5f * 0.0174533f - bias_[i];       // +-500 deg/s
    }
    return true;
  }

 private:
  static constexpr uint8_t ADDR = 0x68;
  void write(uint8_t reg, uint8_t val) { Wire.beginTransmission(ADDR); Wire.write(reg); Wire.write(val); Wire.endTransmission(); }
  float bias_[3] = {0, 0, 0};
};

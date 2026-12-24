// State machine, safety and balance control for the DC-motor robot.
#pragma once
#include <Arduino.h>
#include <math.h>
#include "actuators.h"
#include "hal.h"

class Robot {
 public:
  enum class State { Disarmed, Balance = 2, Fault };       // numbers match the ROS 2 bridge
  static constexpr float DT = 0.005f;
  Robot(IImu& imu, DcMotor& ml, DcMotor& mr, Encoder& el, Encoder& er, Servo& sl, Servo& sr)
      : imu_(imu), ml_(ml), mr_(mr), el_(el), er_(er), sl_(sl), sr_(sr) {}

  void begin() {
    pinMode(PIN_ESTOP, INPUT_PULLUP);
    ml_.begin(); mr_.begin(); el_.begin(); er_.begin(); sl_.begin(); sr_.begin();
    imuOk_ = imu_.begin();
    Serial.printf("# boot imu=%d motors=%d\n", imuOk_, ENABLE_MOTORS);
  }
  State state() const { return state_; }
  void drive(float v, float w, float h) {
    v_ = clip(v, V_LIMIT); w_ = clip(w, W_LIMIT);
    h_ = clip((h - 0.385f) / 0.04f, 1.f);                  // bridge sends height in metres
    lastHost_ = millis();
  }
  void arm() {
    if (!imuOk_ || fresh_ == false) Serial.println("# cannot arm: IMU not ready");
    else if (estop()) Serial.println("# cannot arm: e-stop open");
    else if (lowBattery()) Serial.println("# cannot arm: battery low");
    else if (fabsf(pitch_ - PITCH_TRIM) > ARM_TILT) Serial.println("# cannot arm: hold the robot upright");
    else { integral_ = 0; v_ = w_ = 0; state_ = State::Balance; Serial.println("# balancing"); }
  }
  void disarm(const char* why, State to = State::Disarmed) {
    state_ = to; v_ = w_ = 0; ml_.drive(0); mr_.drive(0);
    Serial.printf("# %s: %s\n", to == State::Fault ? "FAULT" : "disarmed", why);
  }
  void update() {                                          // call every DT seconds
    ImuSample s;
    fresh_ = imuOk_ && imu_.read(s);
    if (fresh_) {                                          // complementary filter
      const float acc = atan2f(-s.acc[0], s.acc[2]);
      pitch_ = seeded_ ? 0.99f * (pitch_ + s.gyr[1] * DT) + 0.01f * acc : acc;
      seeded_ = true;
    }
    const float al = el_.angle(), ar = er_.angle();
    wl_ += 0.3f * ((al - lastL_) / DT - wl_); wr_ += 0.3f * ((ar - lastR_) / DT - wr_);
    lastL_ = al; lastR_ = ar;
    if (millis() - lastHost_ > HOST_TIMEOUT_MS) v_ = w_ = 0;
    if (state_ == State::Balance) {
      if (estop()) disarm("e-stop", State::Fault);
      else if (!fresh_) disarm("IMU read failed", State::Fault);
      else if (fabsf(pitch_) > TILT_LIMIT) disarm("tilt", State::Fault);
      else if (lowBattery()) disarm("battery low", State::Fault);
    }
    if (state_ == State::Balance) {
      const float err = 0.5f * (wl_ + wr_) * WHEEL_RADIUS - v_;
      integral_ = clip(integral_ + err * DT, 1.f);
      // too fast (err > 0) -> drive further under, so the body tips back
      const float u = KP * (pitch_ - PITCH_TRIM) + KD * s.gyr[1] + KV * err + KI * integral_;
      const float turn = KTURN * (w_ - s.gyr[2]) + 0.1f * w_;
      ml_.drive(u - turn); mr_.drive(u + turn);
    }
    sl_.height(h_); sr_.height(h_);
    if (++tick_ % 4 == 0) report(s, al, ar);
  }

 private:
  static float clip(float x, float lim) { return x > lim ? lim : (x < -lim ? -lim : x); }
  static bool estop() { return digitalRead(PIN_ESTOP) == HIGH; }
  bool lowBattery() {
    const float v = analogReadMilliVolts(PIN_VBAT) * 0.001f * (122.f / 22.f);
    low_ = v < VBAT_MIN ? low_ + 1 : 0;
    return low_ > 100 || (state_ != State::Balance && v < VBAT_MIN);
  }
  void report(const ImuSample& s, float al, float ar) const {   // same layout as the CAN firmware
    Serial.printf("S %d %.3f %.3f %.3f %.3f %.2f %.2f %.2f", (int)state_, pitch_, s.gyr[0], s.gyr[1], s.gyr[2],
                  s.acc[0], s.acc[1], s.acc[2]);
    Serial.printf(" %.3f 0 %.3f %.3f 0 %.3f 0 0 %.2f 0 0 %.2f\n", h_, al, h_, ar, wl_, wr_);
  }
  IImu& imu_; DcMotor& ml_; DcMotor& mr_; Encoder& el_; Encoder& er_; Servo& sl_; Servo& sr_;
  State state_ = State::Disarmed;
  bool imuOk_ = false, fresh_ = false, seeded_ = false;
  float pitch_ = 0, v_ = 0, w_ = 0, h_ = 0, integral_ = 0, wl_ = 0, wr_ = 0, lastL_ = 0, lastR_ = 0;
  uint32_t lastHost_ = 0, tick_ = 0; int low_ = 0;
};

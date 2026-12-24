// The robot: state machine, safety checks and control. Knows only the interfaces in hal.h.
#pragma once
#include <Arduino.h>
#include "config.h"
#include "hal.h"
#include "brain.h"

class Robot {
 public:
  enum class State { Disarmed, Rising, Balance, Fault };
  static constexpr int N = 6;                 // hip_L knee_L wheel_L hip_R knee_R wheel_R
  static constexpr float DT = 0.004f;

  Robot(IMotor* const (&motors)[N], IImu& imu) : imu_(imu) {
    for (int i = 0; i < N; i++) motors_[i] = motors[i];
  }

  void begin(bool canOk) {
    pinMode(PIN_ESTOP, INPUT_PULLUP);
    canOk_ = canOk;
    imuOk_ = imu_.begin();
    Serial.printf("# boot can=%d imu=%d torque=%d\n", canOk_, imuOk_, ENABLE_TORQUE);
    if (canOk_) for (IMotor* m : motors_) m->enable();
  }

  State state() const { return state_; }

  void drive(float v, float w, float h) {
    cmdV_ = clip(v, -V_LIMIT, V_LIMIT); cmdW_ = clip(w, -W_LIMIT, W_LIMIT); cmdH_ = clip(h, 0.32f, 0.41f);
    lastHost_ = millis();
  }

  void arm() {
    lastHost_ = millis();
    ImuSample s;
    if (!imuOk_ || !canOk_ || !imu_.read(s)) Serial.println("# cannot arm: IMU or CAN not ready");
    else if (estop()) Serial.println("# cannot arm: e-stop open");
    else if (!motorsAlive()) Serial.println("# cannot arm: a motor is not replying");
    else if (fabsf(atan2f(-s.acc[0], s.acc[2])) > ARM_TILT) Serial.println("# cannot arm: hold the robot upright");
    else {
      brain_.reset(); cmdV_ = cmdW_ = 0; riseT_ = 0;
      for (int i = 0; i < N; i++) riseFrom_[i] = motors_[i]->state().pos;
      state_ = State::Rising;
      Serial.println(ENABLE_TORQUE ? "# armed" : "# armed (DRY RUN, ENABLE_TORQUE is 0)");
    }
  }

  void disarm(const char* why, State to = State::Disarmed) {
    state_ = to; cmdV_ = cmdW_ = 0;
    for (IMotor* m : motors_) m->relax();
    Serial.printf("# %s: %s\n", to == State::Fault ? "FAULT" : "disarmed", why);
  }

  void update() {                             // call every DT seconds
    SensorPkt in{}; ActuatorPkt out{};
    ImuSample s;
    const bool fresh = imuOk_ && imu_.read(s);
    const bool armed = state_ == State::Rising || state_ == State::Balance;
    if (millis() - lastHost_ > HOST_TIMEOUT_MS) cmdV_ = cmdW_ = 0;
    in.dt = DT;
    memcpy(in.accel, s.acc, sizeof(s.acc)); memcpy(in.gyro, s.gyr, sizeof(s.gyr));
    in.wheel_vel[0] = motors_[2]->state().vel; in.wheel_vel[1] = motors_[5]->state().vel;
    in.cmd_v = cmdV_; in.cmd_w = cmdW_; in.cmd_h = cmdH_;
    if (fresh) brain_.step(in, out);

    if (armed) {
      if (estop()) disarm("e-stop", State::Fault);
      else if (!fresh) disarm("IMU read failed", State::Fault);
      else if (!motorsAlive()) disarm("motor feedback lost", State::Fault);
      else if (fabsf(out.dbg_pitch) > TILT_LIMIT) disarm("tilt", State::Fault);
    }

    switch (state_) {
      case State::Rising:  rise(out); break;
      case State::Balance: balance(out); break;
      default:             for (IMotor* m : motors_) m->relax();   // zero torque, still gets feedback
    }
    if (++tick_ % 5 == 0) report(out.dbg_pitch, s);
  }

 private:
  static float clip(float x, float lo, float hi) { return x < lo ? lo : (x > hi ? hi : x); }
  static bool isWheel(int i) { return i % 3 == 2; }
  static float legGoal(int i, const ActuatorPkt& a) {
    return i % 3 == 0 ? clip(a.hip, HIP_MIN, HIP_MAX) : clip(a.knee, KNEE_MIN, KNEE_MAX);
  }
  static bool estop() { return digitalRead(PIN_ESTOP) == HIGH; }
  bool motorsAlive() const {
    for (const IMotor* m : motors_)
      if (!m->state().ok || millis() - m->state().seen > FEEDBACK_TIMEOUT_MS) return false;
    return true;
  }
  void rise(const ActuatorPkt& a) {           // ease the legs into position over 3 s, wheels off
    riseT_ += DT;
    const float k = clip(riseT_ / 3.f, 0.f, 1.f);
    for (int i = 0; i < N; i++) {
      if (isWheel(i)) motors_[i]->relax();
      else motors_[i]->command(riseFrom_[i] + k * (legGoal(i, a) - riseFrom_[i]), LEG_KP, LEG_KD, 0);
    }
    if (k < 1.f) return;
    if (fabsf(a.dbg_pitch) <= ARM_TILT) { brain_.reset(); state_ = State::Balance; Serial.println("# balancing"); }
    else disarm("not upright after standing");
  }
  void balance(const ActuatorPkt& a) {
    for (int i = 0; i < N; i++) {
      if (isWheel(i)) motors_[i]->command(0, 0, 0, clip(a.wheel_tau[i / 3] * WHEEL_SCALE, -WHEEL_LIMIT, WHEEL_LIMIT));
      else motors_[i]->command(legGoal(i, a), LEG_KP, LEG_KD, 0);
    }
  }
  void report(float pitch, const ImuSample& s) const {
    Serial.printf("S %d %.3f %.3f %.3f %.3f %.2f %.2f %.2f", (int)state_, pitch, s.gyr[0], s.gyr[1], s.gyr[2],
                  s.acc[0], s.acc[1], s.acc[2]);
    for (const IMotor* m : motors_) Serial.printf(" %.3f", m->state().pos);
    for (const IMotor* m : motors_) Serial.printf(" %.2f", m->state().vel);
    Serial.println();
  }

  IMotor* motors_[N];
  IImu& imu_;
  Brain brain_;
  State state_ = State::Disarmed;
  bool imuOk_ = false, canOk_ = false;
  float cmdV_ = 0, cmdW_ = 0, cmdH_ = 0.385f, riseFrom_[N] = {0}, riseT_ = 0;
  uint32_t lastHost_ = 0, tick_ = 0;
};

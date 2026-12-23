// The robot's "brain": a port of the PID cascade in wheeled_biped_mujoco.py.
// Pure C++ (no Arduino calls) so the exact same code runs on the ESP32-S3 and in the PC host test.
//
// Unlike the pure-Python demo, this brain does NOT get the true state. Like a real robot it only sees
//   - gyro + accelerometer  -> complementary filter -> pitch
//   - wheel encoder speeds  -> forward speed (wheel speed + body pitch rate)
#pragma once
#include <math.h>
#include "protocol.h"

struct PID {
  float kp, ki, kd, i_lim, out_lim, i = 0.f;
  PID(float kp_, float ki_, float kd_, float i_lim_, float out_lim_)
      : kp(kp_), ki(ki_), kd(kd_), i_lim(i_lim_), out_lim(out_lim_) {}
  void reset() { i = 0.f; }
  static float clampf(float x, float lo, float hi) { return x < lo ? lo : (x > hi ? hi : x); }
  float operator()(float err, float dt, float derr = 0.f) {
    i = clampf(i + err * dt * ki, -i_lim, i_lim);
    return clampf(kp * err + i + kd * derr, -out_lim, out_lim);
  }
};

class Brain {
 public:
  // ---- robot geometry (from the CAD numbers used in robot.xml), metres ----
  static constexpr float WHEEL_R = 0.06f;
  static constexpr float H_MIN = 0.31f, H_MAX = 0.42f;
  static constexpr float WHEEL_TORQUE_MAX = 4.0f;
  static constexpr float G = 9.81f;

  Brain()
      : pid_pitch(38.0f, 3.0f, 2.6f, 1.5f, WHEEL_TORQUE_MAX),
        pid_vel(0.35f, 0.15f, 0.0f, 0.15f, 0.25f),
        pid_yaw(0.9f, 0.5f, 0.0f, 1.0f, 2.0f) {
    // thigh: hip(0.013,0.445) -> inner(-0.141,0.257);  shank: inner -> hub(0,0.06)
    l_thigh = sqrtf(0.154f * 0.154f + 0.188f * 0.188f);
    l_shank = sqrtf(0.141f * 0.141f + 0.197f * 0.197f);
    tx = -0.013f;                                    // axle sits 13 mm behind the hip
    h_def = 0.385f;
    reset();
  }

  void reset() {
    pid_pitch.reset(); pid_vel.reset(); pid_yaw.reset();
    have_pitch = false; pitch = 0.f; pitch_ref = 0.f; v_est = 0.f;
    h_now = h_def;
  }

  void step(const SensorPkt& s, ActuatorPkt& a) {
    const float dt = s.dt;
    if (s.flags & SENSOR_FLAG_RESET) reset();

    // ---- 1. attitude: complementary filter (gyro integrates, accel corrects slowly) ----
    const float gy = s.gyro[1], gz = s.gyro[2];
    const float acc_pitch = atan2f(-s.accel[0], s.accel[2]);   // + = leaning forward
    const float an = sqrtf(s.accel[0]*s.accel[0] + s.accel[1]*s.accel[1] + s.accel[2]*s.accel[2]);
    if (!have_pitch) {
      // seed from gravity only if the accelerometer actually reads ~1 g (not free fall); else assume upright
      if (fabsf(an - G) < 0.3f * G) { pitch = acc_pitch; have_pitch = true; }
      else pitch = 0.f;
    } else {
      pitch += gy * dt;
      if (fabsf(an - G) < 2.5f) {                              // ignore accel while it is being shaken
        const float k = dt / (TAU_ACC + dt);
        pitch += k * (acc_pitch - pitch);
      }
    }

    // ---- 2. forward speed of the body from encoders + gyro ----
    // wheel ground speed R*w, plus the swing of the body about the axle (K_GY ~ effective lever arm [m]).
    // The wheels are light, so their speed reacts instantly to torque; low-pass it, otherwise the speed
    // loop feeds back into the wheel torque too fast and rings.
    const float v_raw = WHEEL_R * 0.5f * (s.wheel_vel[0] + s.wheel_vel[1]) + K_GY * gy;
    v_est += (dt / (TAU_V + dt)) * (v_raw - v_est);

    a.seq = s.seq; a.flags = 0;
    a.dbg_pitch = pitch; a.dbg_v = v_est;

    // ---- 3. leg height: slew-limited, 2-link IK ----
    float hc = PID::clampf(s.cmd_h, H_MIN, H_MAX);
    float dh = PID::clampf(hc - h_now, -0.15f * dt, 0.15f * dt);
    h_now += dh;
    leg_ik(h_now, a.hip, a.knee);

    // ---- 4. balance + speed + yaw cascade ----
    if (fabsf(pitch) > 0.9f) {                                 // fallen -> cut the motors
      a.wheel_tau[0] = a.wheel_tau[1] = 0.f;
      a.flags |= ACT_FLAG_FALLEN;
      a.dbg_pitch_ref = pitch_ref;
      return;
    }
    pitch_ref = pid_vel(s.cmd_v - v_est, dt);                  // speed error -> lean angle
    const float u = pid_pitch(pitch - pitch_ref, dt, gy);      // lean -> common wheel torque
    const float tau_yaw = pid_yaw(s.cmd_w - gz, dt);           // yaw-rate error -> differential torque
    a.wheel_tau[0] = PID::clampf(u - tau_yaw, -WHEEL_TORQUE_MAX, WHEEL_TORQUE_MAX);
    a.wheel_tau[1] = PID::clampf(u + tau_yaw, -WHEEL_TORQUE_MAX, WHEEL_TORQUE_MAX);
    a.dbg_pitch_ref = pitch_ref;
  }

 private:
  static constexpr float TAU_ACC = 0.8f;   // complementary-filter time constant [s]
  static constexpr float TAU_V = 0.08f;    // speed-estimate low-pass [s]
  static constexpr float K_GY = 0.35f;     // body-swing lever arm in the speed estimate [m]

  PID pid_pitch, pid_vel, pid_yaw;
  float l_thigh, l_shank, tx, h_def;
  bool have_pitch;
  float pitch, pitch_ref, v_est, h_now;

  void leg_ik(float h, float& hip, float& knee) const {
    const float tz = -h, D = sqrtf(tx * tx + tz * tz);
    const float gamma = atan2f(-tx, -tz);
    float c1 = (l_thigh * l_thigh + D * D - l_shank * l_shank) / (2.f * l_thigh * D);
    float c2 = (l_shank * l_shank + D * D - l_thigh * l_thigh) / (2.f * l_shank * D);
    const float delta = acosf(PID::clampf(c1, -1.f, 1.f));
    const float eps   = acosf(PID::clampf(c2, -1.f, 1.f));
    const float alpha = gamma + delta, beta = gamma - eps;
    hip = alpha; knee = beta - alpha;
  }
};

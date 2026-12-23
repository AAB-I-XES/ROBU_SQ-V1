// EDIT THIS FILE to match your hardware. Defaults are conservative guesses, not measured values.
#pragma once
#include <stdint.h>

// ---- pins (ESP32-S3) ----
constexpr int PIN_CAN_TX = 4, PIN_CAN_RX = 5;     // to a 3.3 V CAN transceiver, e.g. SN65HVD230
constexpr int PIN_SDA = 8, PIN_SCL = 9;           // MPU6050
constexpr int PIN_ESTOP = 7;                      // normally-closed switch to GND: open = stop

// ---- motors, order: hip_L knee_L wheel_L hip_R knee_R wheel_R ----
struct Motor { uint8_t id; float sign; float zero; };   // joint = sign * (motor - zero)
constexpr Motor MOTORS[6] = {
  {1, +1.f, 0.f}, {2, +1.f, 0.f}, {3, +1.f, 0.f},
  {4, +1.f, 0.f}, {5, +1.f, 0.f}, {6, +1.f, 0.f}};

// MIT-mode ranges. They DIFFER BY MOTOR MODEL: copy yours from the motor manual.
constexpr float P_MAX = 12.5f, V_MAX_M = 45.f, T_MAX = 18.f, KP_MAX = 500.f, KD_MAX = 5.f;

// ---- safety limits (start low, raise slowly) ----
constexpr float LEG_KP = 40.f, LEG_KD = 2.f;
constexpr float WHEEL_SCALE = 0.3f;               // fraction of the balancer's wheel torque
constexpr float WHEEL_LIMIT = 1.5f;               // N*m
constexpr float TILT_LIMIT = 0.6f;                // rad, disarm beyond this
constexpr float ARM_TILT = 0.15f;                 // rad, must be this upright to arm
constexpr float V_LIMIT = 0.3f, W_LIMIT = 0.8f;
constexpr uint32_t FEEDBACK_TIMEOUT_MS = 50, HOST_TIMEOUT_MS = 500;
// joint angle limits [rad]: 0 = leg straight down, positive = lower end swings backward
constexpr float HIP_MIN = -0.3f, HIP_MAX = 1.4f, KNEE_MIN = -2.4f, KNEE_MAX = 0.0f;

// Leave at 0 until wiring, signs and zeros are checked. 0 = sensors only, motors never get torque.
#define ENABLE_TORQUE 0

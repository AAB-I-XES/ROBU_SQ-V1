// DC-motor + 2-servo robot on the hardware/dc board. EDIT THIS to match your parts.
#pragma once
#include <stdint.h>
constexpr int PIN_SDA = 8, PIN_SCL = 9, PIN_ESTOP = 7, PIN_VBAT = 1;
constexpr int PIN_ML1 = 10, PIN_ML2 = 11, PIN_MR1 = 12, PIN_MR2 = 13;
constexpr int PIN_ENC_LA = 15, PIN_ENC_LB = 16, PIN_ENC_RA = 17, PIN_ENC_RB = 18;
constexpr int PIN_SERVO_L = 4, PIN_SERVO_R = 5;

constexpr float COUNTS_PER_REV = 660.f;      // A-channel rising edges per WHEEL turn: measure yours
constexpr float WHEEL_RADIUS = 0.035f;       // m
constexpr float MOTOR_SIGN_L = 1, MOTOR_SIGN_R = 1, ENC_SIGN_L = 1, ENC_SIGN_R = 1;
constexpr int SERVO_L_US = 1500, SERVO_R_US = 1500;      // standing pulse width
constexpr int SERVO_L_DIR = 1, SERVO_R_DIR = -1;         // mirrored legs
constexpr int SERVO_RANGE_US = 250;                      // travel from crouch to tall

// balance gains are STARTING GUESSES, output is PWM duty (-1..1)
constexpr float KP = 2.5f, KD = 0.08f, KV = 0.25f, KI = 0.08f, KTURN = 0.15f;
constexpr float PITCH_TRIM = 0.0f;           // rad, lean at which your robot balances
constexpr float DUTY_LIMIT = 0.35f;          // raise slowly
constexpr float TILT_LIMIT = 0.6f, ARM_TILT = 0.15f, V_LIMIT = 0.3f, W_LIMIT = 0.8f, VBAT_MIN = 9.6f;
constexpr uint32_t HOST_TIMEOUT_MS = 500;

#define ENABLE_MOTORS 0                      // 0 = wheels never driven

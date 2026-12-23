// Wire protocol between the MuJoCo "virtual robot" (PC) and the ESP32-S3 "brain".
// Little-endian, packed.  Frame = 0xAA 0x55 | payload | CRC8(payload)
//
//   PC  -> ESP32 : SensorPkt   (51 B payload, 54 B frame)   one per control tick
//   ESP32 -> PC  : ActuatorPkt (33 B payload, 36 B frame)   one reply per SensorPkt
//
// Keep this file in sync with the struct formats at the top of sim/esp32_hil.py.
#pragma once
#include <stdint.h>

#define SYNC0 0xAA
#define SYNC1 0x55

#define SENSOR_FLAG_RESET 0x01   // PC says: robot was reset -> clear integrators / filters
#define ACT_FLAG_FALLEN   0x01   // brain says: |pitch| too large, wheels cut

#pragma pack(push, 1)
struct SensorPkt {           // simulated sensors + operator command
  uint16_t seq;
  uint8_t  flags;
  float    dt;               // control period [s]
  float    gyro[3];          // rad/s,  body frame  (x roll, y pitch, z yaw)
  float    accel[3];         // m/s^2,  body frame, includes gravity (+z up at rest)
  float    wheel_vel[2];     // rad/s,  L,R encoder velocity (relative to shank)
  float    cmd_v;            // m/s     forward speed command
  float    cmd_w;            // rad/s   yaw-rate command
  float    cmd_h;            // m       leg height command
};

struct ActuatorPkt {         // what the brain wants the motors to do
  uint16_t seq;              // echo of SensorPkt.seq
  uint8_t  flags;
  float    wheel_tau[2];     // N*m  L,R
  float    hip;              // rad  position target (both legs)
  float    knee;             // rad  position target (both legs)
  float    dbg_pitch;        // rad  brain's own pitch estimate
  float    dbg_v;            // m/s  brain's own speed estimate
  float    dbg_pitch_ref;    // rad
  uint16_t compute_us;       // time the ESP32 spent computing this reply
};
#pragma pack(pop)

static_assert(sizeof(SensorPkt) == 51, "SensorPkt size");
static_assert(sizeof(ActuatorPkt) == 33, "ActuatorPkt size");

constexpr unsigned SENSOR_FRAME_LEN = 2 + sizeof(SensorPkt) + 1;
constexpr unsigned ACT_FRAME_LEN    = 2 + sizeof(ActuatorPkt) + 1;

inline uint8_t crc8(const uint8_t* p, unsigned n) {
  uint8_t c = 0;
  while (n--) {
    c ^= *p++;
    for (int i = 0; i < 8; i++) c = (c & 0x80) ? (uint8_t)((c << 1) ^ 0x07) : (uint8_t)(c << 1);
  }
  return c;
}

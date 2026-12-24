// Hardware interfaces. To use different parts, write a new class for one of these.
#pragma once
#include <stdint.h>

struct MotorState { float pos = 0, vel = 0, tau = 0; uint32_t seen = 0; bool ok = false; };
struct ImuSample  { float acc[3] = {0, 0, 0}, gyr[3] = {0, 0, 0}; };

class IMotor {                       // everything in JOINT coordinates
 public:
  virtual ~IMotor() = default;
  virtual void enable() = 0;
  virtual void command(float q, float kp, float kd, float tau) = 0;
  virtual const MotorState& state() const = 0;
  void relax() { command(0, 0, 0, 0); }
};

class IImu {
 public:
  virtual ~IImu() = default;
  virtual bool begin() = 0;
  virtual bool read(ImuSample& out) = 0;
};

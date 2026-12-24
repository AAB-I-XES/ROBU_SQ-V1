// Real-robot firmware: 250 Hz balance + leg control, USB link to ROS 2.
// This file only builds the objects and schedules them.
#include <Arduino.h>
#include "config.h"
#include "mit_motor.h"
#include "mpu6050.h"
#include "robot.h"
#include "host_link.h"

static CanBus bus;
static MitMotor motors[Robot::N] = {MitMotor(MOTORS[0]), MitMotor(MOTORS[1]), MitMotor(MOTORS[2]),
                                    MitMotor(MOTORS[3]), MitMotor(MOTORS[4]), MitMotor(MOTORS[5])};
static IMotor* const joints[Robot::N] = {&motors[0], &motors[1], &motors[2], &motors[3], &motors[4], &motors[5]};
static Mpu6050 imu;
static Robot robot(joints, imu);
static HostLink host(robot);
static uint32_t nextTick = 0;

void setup() {
  Serial.begin(921600);
  delay(1000);
  robot.begin(bus.begin());
  nextTick = micros();
}

void loop() {
  host.poll();
  bus.poll(motors, Robot::N);
  if ((int32_t)(micros() - nextTick) < 0) return;
  nextTick = micros() + 4000;
  robot.update();
}

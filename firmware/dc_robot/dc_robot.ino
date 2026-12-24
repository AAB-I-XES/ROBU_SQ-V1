#include <Arduino.h>
#include "config.h"
#include "mpu6050.h"
#include "actuators.h"
#include "robot.h"
#include "host_link.h"

static Mpu6050 imu;
static DcMotor motorL(PIN_ML1, PIN_ML2, 0, MOTOR_SIGN_L), motorR(PIN_MR1, PIN_MR2, 2, MOTOR_SIGN_R);
static Encoder encL(PIN_ENC_LA, PIN_ENC_LB, ENC_SIGN_L), encR(PIN_ENC_RA, PIN_ENC_RB, ENC_SIGN_R);
static Servo servoL(PIN_SERVO_L, 4, SERVO_L_US, SERVO_L_DIR), servoR(PIN_SERVO_R, 5, SERVO_R_US, SERVO_R_DIR);
static Robot robot(imu, motorL, motorR, encL, encR, servoL, servoR);
static HostLink host(robot);
static uint32_t nextTick = 0;

void setup() {
  Serial.begin(921600);
  delay(1000);
  robot.begin();
  nextTick = micros();
}
void loop() {
  host.poll();
  if ((int32_t)(micros() - nextTick) < 0) return;
  nextTick = micros() + 5000;
  robot.update();
}

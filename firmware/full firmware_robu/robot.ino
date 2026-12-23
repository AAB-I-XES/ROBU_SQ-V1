// Real-robot firmware: 250 Hz balance + leg control, USB link to ROS 2.
// Host -> robot lines:  "C v w h"  drive command,  "A 1" arm,  "A 0" disarm
// Robot -> host (50 Hz): "S state pitch gx gy gz ax ay az  q0..q5  dq0..dq5"
#include <Arduino.h>
#include "config.h"
#include "hw.h"
#include "brain.h"

enum State { DISARMED, RISING, BALANCE, FAULT };
static State state = DISARMED;
static Brain brain;
static bool imuOk = false, canOk = false;
static float cmdV = 0, cmdW = 0, cmdH = 0.385f, riseFrom[6], riseT = 0;
static uint32_t lastHost = 0, nextTick = 0, tick = 0;

static float clip(float x, float lo, float hi) { return x < lo ? lo : (x > hi ? hi : x); }

static void disarm(State s, const char* why) {
  state = s; cmdV = cmdW = 0;
  for (int i = 0; i < 6; i++) motorCommand(i, 0, 0, 0, 0);
  Serial.printf("# %s: %s\n", s == FAULT ? "FAULT" : "disarmed", why);
}
static bool motorsAlive() {
  for (int i = 0; i < 6; i++)
    if (!motor[i].ok || millis() - motor[i].seen > FEEDBACK_TIMEOUT_MS) return false;
  return true;
}
static bool estop() { return digitalRead(PIN_ESTOP) == HIGH; }

static void handleLine(char* s) {
  float v, w, h; int a;
  if (sscanf(s, "C %f %f %f", &v, &w, &h) == 3 && isfinite(v) && isfinite(w) && isfinite(h)) {
    cmdV = clip(v, -V_LIMIT, V_LIMIT); cmdW = clip(w, -W_LIMIT, W_LIMIT); cmdH = clip(h, 0.32f, 0.41f);
    lastHost = millis();
  } else if (sscanf(s, "A %d", &a) == 1) {
    lastHost = millis();
    if (a == 0) { disarm(DISARMED, "host"); return; }
    float acc[3], g[3];
    if (!imuOk || !canOk || !imuRead(acc, g)) Serial.println("# cannot arm: IMU or CAN not ready");
    else if (estop()) Serial.println("# cannot arm: e-stop open");
    else if (!motorsAlive()) Serial.println("# cannot arm: a motor is not replying");
    else if (fabsf(atan2f(-acc[0], acc[2])) > ARM_TILT) Serial.println("# cannot arm: hold the robot upright");
    else {
      brain.reset(); cmdV = cmdW = 0; riseT = 0;
      for (int i = 0; i < 6; i++) riseFrom[i] = motor[i].pos;
      state = RISING;
      Serial.println(ENABLE_TORQUE ? "# armed" : "# armed (DRY RUN, ENABLE_TORQUE is 0)");
    }
  }
}

void setup() {
  Serial.begin(921600);
  pinMode(PIN_ESTOP, INPUT_PULLUP);
  delay(1000);
  canOk = canBegin();
  imuOk = imuBegin();
  Serial.printf("# boot can=%d imu=%d torque=%d\n", canOk, imuOk, ENABLE_TORQUE);
  if (canOk) for (int i = 0; i < 6; i++) motorMode(i, true);
  nextTick = micros();
}

void loop() {
  static char line[64]; static unsigned n = 0;
  while (Serial.available()) {
    const char c = Serial.read();
    if (c == '\n') { line[n] = 0; handleLine(line); n = 0; }
    else if (n < sizeof(line) - 1) line[n++] = c;
    else n = 0;
  }
  canPoll();
  if ((int32_t)(micros() - nextTick) < 0) return;
  nextTick = micros() + 4000;
  tick++;

  SensorPkt s{}; ActuatorPkt a{};
  float acc[3] = {0, 0, 0}, gyr[3] = {0, 0, 0};
  const bool fresh = imuOk && imuRead(acc, gyr);
  const bool armed = state == RISING || state == BALANCE;
  s.dt = 0.004f;
  memcpy(s.accel, acc, sizeof(acc)); memcpy(s.gyro, gyr, sizeof(gyr));
  s.wheel_vel[0] = motor[2].vel; s.wheel_vel[1] = motor[5].vel;
  if (millis() - lastHost > HOST_TIMEOUT_MS) cmdV = cmdW = 0;
  s.cmd_v = cmdV; s.cmd_w = cmdW; s.cmd_h = cmdH;
  if (fresh) brain.step(s, a);

  if (armed) {
    if (estop()) disarm(FAULT, "e-stop");
    else if (!fresh) disarm(FAULT, "IMU read failed");
    else if (!motorsAlive()) disarm(FAULT, "motor feedback lost");
    else if (fabsf(a.dbg_pitch) > TILT_LIMIT) disarm(FAULT, "tilt");
  }

  const float hip = clip(a.hip, HIP_MIN, HIP_MAX), knee = clip(a.knee, KNEE_MIN, KNEE_MAX);
  if (state == RISING) {                                   // ease the legs into position over 3 s, wheels off
    riseT += 0.004f;
    const float k = clip(riseT / 3.f, 0.f, 1.f);
    for (int i = 0; i < 6; i++) {
      const bool wheel = i % 3 == 2;
      const float goal = i % 3 == 0 ? hip : knee;
      motorCommand(i, wheel ? 0 : riseFrom[i] + k * (goal - riseFrom[i]), wheel ? 0 : LEG_KP, wheel ? 0 : LEG_KD, 0);
    }
    if (k >= 1.f) {
      if (fabsf(a.dbg_pitch) <= ARM_TILT) { brain.reset(); state = BALANCE; Serial.println("# balancing"); }
      else disarm(DISARMED, "not upright after standing");
    }
  } else if (state == BALANCE) {
    for (int i = 0; i < 6; i++) {
      if (i % 3 == 2) {
        const float tau = clip(a.wheel_tau[i / 3] * WHEEL_SCALE, -WHEEL_LIMIT, WHEEL_LIMIT);
        motorCommand(i, 0, 0, 0, tau);
      } else motorCommand(i, i % 3 == 0 ? hip : knee, LEG_KP, LEG_KD, 0);
    }
  } else {
    for (int i = 0; i < 6; i++) motorCommand(i, 0, 0, 0, 0);   // zero torque, still gets feedback
  }

  if (tick % 5 == 0) {
    Serial.printf("S %d %.3f %.3f %.3f %.3f %.2f %.2f %.2f", (int)state, a.dbg_pitch, gyr[0], gyr[1], gyr[2], acc[0], acc[1], acc[2]);
    for (int i = 0; i < 6; i++) Serial.printf(" %.3f", motor[i].pos);
    for (int i = 0; i < 6; i++) Serial.printf(" %.2f", motor[i].vel);
    Serial.println();
  }
}

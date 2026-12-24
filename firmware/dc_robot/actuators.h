// DC motor (DRV8871), quadrature encoder and hobby servo classes (Arduino-ESP32 core 2.x).
#pragma once
#include <Arduino.h>
#include "config.h"

class DcMotor {
 public:
  DcMotor(int in1, int in2, int ch, float sign) : in1_(in1), in2_(in2), ch_(ch), sign_(sign) {}
  void begin() {
    ledcSetup(ch_, 20000, 10); ledcSetup(ch_ + 1, 20000, 10);
    ledcAttachPin(in1_, ch_); ledcAttachPin(in2_, ch_ + 1);
    drive(0);
  }
  void drive(float duty) {                   // -1..1; 0 = coast
    duty *= sign_;
#if !ENABLE_MOTORS
    duty = 0;
#endif
    duty = duty > DUTY_LIMIT ? DUTY_LIMIT : (duty < -DUTY_LIMIT ? -DUTY_LIMIT : duty);
    ledcWrite(ch_, duty > 0 ? (int)(duty * 1023) : 0);
    ledcWrite(ch_ + 1, duty < 0 ? (int)(-duty * 1023) : 0);
  }
 private:
  int in1_, in2_, ch_; float sign_;
};

class Encoder {
 public:
  Encoder(int a, int b, float sign) : a_(a), b_(b), sign_(sign) {}
  void begin() {
    pinMode(a_, INPUT_PULLUP); pinMode(b_, INPUT_PULLUP);
    attachInterruptArg(digitalPinToInterrupt(a_), isr, this, RISING);
  }
  float angle() const { return sign_ * count_ * 6.2831853f / COUNTS_PER_REV; }   // rad
 private:
  static void IRAM_ATTR isr(void* p) {
    Encoder* e = static_cast<Encoder*>(p);
    e->count_ += digitalRead(e->b_) ? -1 : 1;
  }
  int a_, b_; float sign_; volatile long count_ = 0;
};

class Servo {
 public:
  Servo(int pin, int ch, int centre, int dir) : pin_(pin), ch_(ch), centre_(centre), dir_(dir) {}
  void begin() { ledcSetup(ch_, 50, 14); ledcAttachPin(pin_, ch_); height(0); }
  void height(float h) {                     // -1 = crouch, 0 = stand, +1 = tall
    h = h > 1 ? 1 : (h < -1 ? -1 : h);
    const int us = centre_ + (int)(dir_ * h * SERVO_RANGE_US);
    ledcWrite(ch_, (uint32_t)us * 16383 / 20000);
  }
 private:
  int pin_, ch_, centre_, dir_;
};

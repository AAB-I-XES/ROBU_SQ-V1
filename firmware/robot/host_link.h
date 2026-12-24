// USB serial commands from the ROS 2 bridge:  "C v w h"  drive,  "A 1" arm,  "A 0" disarm
#pragma once
#include <Arduino.h>
#include "robot.h"

class HostLink {
 public:
  explicit HostLink(Robot& robot) : robot_(robot) {}
  void poll() {
    while (Serial.available()) {
      const char c = Serial.read();
      if (c == '\n') { line_[n_] = 0; handle(line_); n_ = 0; }
      else if (n_ < sizeof(line_) - 1) line_[n_++] = c;
      else n_ = 0;
    }
  }

 private:
  void handle(const char* s) {
    float v, w, h; int a;
    if (sscanf(s, "C %f %f %f", &v, &w, &h) == 3 && isfinite(v) && isfinite(w) && isfinite(h)) robot_.drive(v, w, h);
    else if (sscanf(s, "A %d", &a) == 1) { if (a) robot_.arm(); else robot_.disarm("host"); }
  }
  Robot& robot_;
  char line_[64];
  unsigned n_ = 0;
};

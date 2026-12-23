// PC stand-in for the ESP32: runs the *same* brain.h, talking the same framed protocol on stdin/stdout.
// Used to test the whole pipeline without hardware:  python esp32_hil.py --headless --host-brain ./host_test/host_brain
#include <cstdio>
#include <cstring>
#include "../esp32_brain/brain.h"

int main() {
  Brain brain;
  uint8_t buf[SENSOR_FRAME_LEN];
  unsigned n = 0;
  int c;
  while ((c = getchar()) != EOF) {
    uint8_t b = (uint8_t)c;
    if (n == 0) { if (b == SYNC0) buf[n++] = b; continue; }
    if (n == 1) { if (b == SYNC1) buf[n++] = b; else n = (b == SYNC0) ? 1 : 0; continue; }
    buf[n++] = b;
    if (n < SENSOR_FRAME_LEN) continue;
    n = 0;
    if (crc8(buf + 2, sizeof(SensorPkt)) != buf[SENSOR_FRAME_LEN - 1]) continue;
    SensorPkt s; memcpy(&s, buf + 2, sizeof s);
    ActuatorPkt a{};
    brain.step(s, a);
    uint8_t out[ACT_FRAME_LEN];
    out[0] = SYNC0; out[1] = SYNC1;
    memcpy(out + 2, &a, sizeof a);
    out[2 + sizeof a] = crc8(out + 2, sizeof a);
    fwrite(out, 1, sizeof out, stdout);
    fflush(stdout);
  }
  return 0;
}

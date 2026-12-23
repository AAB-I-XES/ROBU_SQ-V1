// Renders every mood to PPM images and checks the mood logic. Run from the repo root.
#include <cassert>
#include <cstdio>
#include <cstdlib>
#include <utility>
#include <vector>
#include "../esp32_brain/face.h"
struct Canvas {
  std::vector<uint16_t> p = std::vector<uint16_t>(240 * 240, 0);
  void px(int x, int y, uint16_t c) { if (x >= 0 && y >= 0 && x < 240 && y < 240) p[y * 240 + x] = c; }
  void fillRect(int x, int y, int w, int h, uint16_t c) { for (int j = y; j < y + h; j++) for (int i = x; i < x + w; i++) px(i, j, c); }
  void fillCircle(int x, int y, int r, uint16_t c) { for (int j = -r; j <= r; j++) for (int i = -r; i <= r; i++) if (i*i + j*j <= r*r) px(x+i, y+j, c); }
  void fillRoundRect(int x, int y, int w, int h, int r, uint16_t c) {
    if (2 * r > h) r = h / 2;
    fillRect(x + r, y, w - 2 * r, h, c); fillRect(x, y + r, w, h - 2 * r, c);
    for (int cx : {x + r, x + w - r - 1}) for (int cy : {y + r, y + h - r - 1}) fillCircle(cx, cy, r, c);
  }
  void drawLine(int x0, int y0, int x1, int y1, uint16_t c) {
    int n = std::max(abs(x1 - x0), abs(y1 - y0)); if (!n) n = 1;
    for (int i = 0; i <= n; i++) px(x0 + (x1 - x0) * i / n, y0 + (y1 - y0) * i / n, c);
  }
};
int main() {
  for (int m = 0; m < MOOD_COUNT; m++) {
    Canvas g; drawFace(g, 240, 240, (Mood)m, false);
    char name[64]; snprintf(name, sizeof name, "/tmp/face%d.ppm", m);
    FILE* f = fopen(name, "wb"); fprintf(f, "P6 240 240 255\n");
    for (uint16_t c : g.p) { unsigned char rgb[3] = {(unsigned char)((c >> 11) * 255 / 31), (unsigned char)(((c >> 5) & 63) * 255 / 63), (unsigned char)((c & 31) * 255 / 31)}; fwrite(rgb, 1, 3, f); }
    fclose(f);
  }
  MoodPicker p; FaceInput in{};
  assert(p.pick(in) == SLEEP);
  in.got_packet = true; in.cmd_h = 0.385f; in.now_ms = in.last_packet_ms = 5000;
  assert(p.pick(in) == NEUTRAL);
  in.fallen = true;  assert(p.pick(in) == FALLEN);
  in.fallen = false; assert(p.pick(in) == RELIEVED);
  in.now_ms = in.last_packet_ms = 7000; in.cmd_v = 0.6f; assert(p.pick(in) == HAPPY);
  in.pitch = 0.3f;   assert(p.pick(in) == WORRIED);
  in.now_ms = 9000;  assert(p.pick(in) == SLEEP);
  puts("face logic OK");
}

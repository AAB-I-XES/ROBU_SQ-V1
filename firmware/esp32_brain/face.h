// Robot face: picks a mood from the robot state and draws it. No Arduino calls, so it also runs on the PC.
// G is any canvas with the Adafruit_GFX methods used below.
#pragma once
#include <math.h>
#include <stdint.h>

enum Mood : uint8_t { SLEEP, NEUTRAL, HAPPY, LOOK_LEFT, LOOK_RIGHT, WORRIED, FALLEN, RELIEVED, FOCUSED, MOOD_COUNT };

struct FaceInput {
  uint32_t now_ms, last_packet_ms;
  bool got_packet, fallen;
  float pitch, pitch_ref, cmd_v, cmd_w, cmd_h;
};

struct MoodPicker {
  bool was_fallen = false;
  uint32_t relieved_until = 0, worried_until = 0;
  Mood pick(const FaceInput& f) {
    if (!f.got_packet || f.now_ms - f.last_packet_ms > 1000) { was_fallen = false; return SLEEP; }
    if (f.fallen) { was_fallen = true; return FALLEN; }
    if (was_fallen) { was_fallen = false; relieved_until = f.now_ms + 1500; worried_until = 0; }
    if (f.now_ms < relieved_until) return RELIEVED;
    if (fabsf(f.pitch - f.pitch_ref) > 0.12f) worried_until = f.now_ms + 400;   // ~7 deg off balance
    if (f.now_ms < worried_until) return WORRIED;
    if (f.cmd_w > 0.3f) return LOOK_LEFT;
    if (f.cmd_w < -0.3f) return LOOK_RIGHT;
    if (f.cmd_h < 0.35f) return FOCUSED;                                        // crouching
    if (fabsf(f.cmd_v) > 0.2f) return HAPPY;
    return NEUTRAL;
  }
};

// Colours are RGB565. Layout scales with the screen size.
template <class G>
void drawFace(G& g, int w, int h, Mood m, bool blink) {
  const uint16_t BG = 0x0000, CYAN = 0x07FF, RED = 0xF800, YEL = 0xFFE0, GRN = 0x07E0, BLUE = 0x001F;
  const int u = (w < h ? w : h) / 12, cx = w / 2, cy = h / 2;
  const int ey = cy - 2 * u, lx = cx - 3 * u, rx = cx + 3 * u, my = cy + 3 * u;
  const uint16_t c = m == FALLEN ? RED : m == WORRIED ? YEL : (m == HAPPY || m == RELIEVED) ? GRN : m == SLEEP ? BLUE : CYAN;
  g.fillRect(0, cy - 5 * u, w, 10 * u, BG);
  auto thick = [&](int x0, int y0, int x1, int y1) {
    for (int d = -u / 5; d <= u / 5; d++) g.drawLine(x0, y0 + d, x1, y1 + d, c);
  };
  auto eye = [&](int x, int dx, int half_h) { g.fillRoundRect(x - u + dx, ey - half_h, 2 * u, 2 * half_h, u / 2, c); };
  auto smile = [&](int x, int y, int r, int dir) {      // dir +1 = U shape, -1 = arch
    thick(x - r, y, x - r / 2, y + dir * r / 2);
    thick(x - r / 2, y + dir * r / 2, x + r / 2, y + dir * r / 2);
    thick(x + r / 2, y + dir * r / 2, x + r, y);
  };

  if (m == FALLEN) {
    for (int x : {lx, rx}) { thick(x - u, ey - u, x + u, ey + u); thick(x - u, ey + u, x + u, ey - u); }
    smile(cx, my + u, 2 * u, -1);
  } else if (m == SLEEP) {
    for (int x : {lx, rx}) thick(x - u, ey, x + u, ey);
    thick(cx - u, my, cx + u, my);
    for (int i = 0; i < 2; i++) {                        // "z z"
      const int x = rx + u + i * u, y = ey - 2 * u - i * u / 2, s = u / 2 + i * u / 6;
      thick(x, y - s, x + s, y - s); thick(x + s, y - s, x, y); thick(x, y, x + s, y);
    }
  } else if (m == HAPPY || m == RELIEVED) {
    for (int x : {lx, rx}) smile(x, ey + u / 2, u, -1);
    smile(cx, my - u / 2, 2 * u, 1);
    if (m == RELIEVED) g.fillCircle(rx + 2 * u, ey, u / 2, 0x07FF);   // sweat drop
  } else if (m == WORRIED) {
    const int hh = blink ? u / 6 : u;
    eye(lx, 0, hh); eye(rx, 0, hh);
    thick(lx - u, ey - 3 * u / 2, lx + u, ey - 2 * u); thick(rx - u, ey - 2 * u, rx + u, ey - 3 * u / 2);
    g.fillCircle(cx, my, u, c); g.fillCircle(cx, my, u / 2, BG);      // "o" mouth
  } else {
    const int dx = m == LOOK_LEFT ? -u : m == LOOK_RIGHT ? u : 0;
    const int hh = blink ? u / 6 : m == FOCUSED ? u / 2 : 3 * u / 2;
    eye(lx, dx, hh); eye(rx, dx, hh);
    if (m == FOCUSED) thick(cx - 3 * u / 2, my, cx + 3 * u / 2, my);
    else smile(cx + dx / 2, my, u, 1);
  }
}

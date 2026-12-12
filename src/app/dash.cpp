// The telemetry dashboard: what the dynamic car is doing, from its Telemetry record. Shared by
// the city viewer and the course viewer.
#include "dash.hpp"
#include <algorithm>
#include <cmath>
#include "render.hpp"

void bar(int x, int y, int w, int h, float share, Color fill, const char* label) {
  DrawRectangle(x, y, w, h, Fade(WHITE, 0.12f));
  DrawRectangle(x, y, int(w * std::clamp(share, 0.f, 1.f)), h, fill);
  DrawText(label, x + 6, y + (h - 14) / 2, 14, WHITE);
}

void dash(const Telemetry& t, const Weather& wx) {
  const int W = 600, H = 318, X = 12, Y = GetScreenHeight() - 34 - H - 10;
  const Color dim = hex(0xB8BCC2), good = hex(0x3FBF7F), warn = hex(0xFFC72C), bad = hex(0xFF6A5F);
  DrawRectangle(X, Y, W, H, Fade(BLACK, 0.68f));
  int y = Y + 10;
  const char* gear = t.electric ? (t.gear < 0 ? "R" : t.gear == 0 ? "N" : "D") : TextFormat(t.gear < 0 ? "R" : t.gear == 0 ? "N" : "%d", t.gear);
  DrawText(TextFormat("%3.0f km/h", t.speed * 3.6f), X + 14, y, 34, WHITE);
  DrawText(TextFormat("gear %s", gear), X + 190, y + 2, 20, WHITE);
  DrawText(TextFormat("%s   %s, road grip %.2f", t.car, wx.name.c_str(), roadFriction(wx)), X + 190, y + 26, 14, dim);
  struct Flag { const char* name; bool on; Color c; };
  const Flag flags[] = {{"ABS", t.abs, warn}, {"TCS", t.tcs, warn}, {"AQUAPLANING", t.hydro > 0.3f, bad}};
  int fx = X + 300;
  for (const Flag& f : flags) {
    DrawText(f.name, fx, y + 4, 16, f.on ? f.c : Fade(WHITE, 0.2f));
    fx += MeasureText(f.name, 16) + 14;
  }
  y += 50;
  float top = t.electric ? 16000 : std::max(1000.f, t.redline + 500);
  bar(X + 14, y, 380, 20, t.rpm / top, !t.electric && t.rpm > t.redline ? bad : hex(0x5B8DEF), TextFormat("%s %5.0f rpm   %4.0f N m", t.electric ? "motor" : "engine", t.rpm, t.engineTorque));
  if (!t.electric) DrawRectangle(X + 14 + int(380 * t.redline / top), y - 2, 2, 24, bad);
  y += 26;
  bar(X + 14, y, 186, 20, t.throttle, good, TextFormat("throttle %3.0f%%", 100 * t.throttle));
  bar(X + 208, y, 186, 20, t.brake, bad, TextFormat("brake %3.0f%%", 100 * t.brake));
  y += 26;
  DrawRectangle(X + 14, y, 380, 20, Fade(WHITE, 0.12f));  // steering: centre is straight ahead, left is left
  int mid = X + 14 + 190, sx = int(-t.steer / 0.62f * 190);
  DrawRectangle(std::min(mid, mid + sx), y, std::abs(sx), 20, hex(0x9B8CFF));
  DrawRectangle(mid, y - 2, 1, 24, WHITE);
  DrawText(TextFormat("steer %+5.1f deg   asked %+.1f m/s2", t.steer * 57.2958f, t.accelAsked), X + 20, y + 3, 14, WHITE);
  y += 30;
  // The four wheels, laid out as on the car seen from above (front at the top).
  const char* names[4] = {"FL", "FR", "RL", "RR"};
  for (int i = 0; i < 4; ++i) {
    int wx = X + 14 + (i % 2) * 192, wy = y + (i / 2) * 82;
    float use = std::max(std::abs(t.slipRatio[i]) / 0.12f, std::abs(t.slipAngle[i]) / 0.10f);  // against dry-road peaks
    Color c = t.load[i] <= 0 ? Fade(WHITE, 0.25f) : use > 1 ? bad : use > 0.5f ? warn : good;
    DrawRectangle(wx, wy, 186, 76, Fade(WHITE, 0.08f));
    DrawRectangle(wx, wy, 5, 76, c);
    DrawText(TextFormat("%s  %4.1f m/s  %4.1f kN", names[i], t.wheelSpeed[i], t.load[i] / 1000), wx + 12, wy + 5, 14, WHITE);
    DrawText(TextFormat("slip %+.1f%%  %+.1f deg", 100 * t.slipRatio[i], t.slipAngle[i] * 57.2958f), wx + 12, wy + 23, 14, dim);
    DrawText(TextFormat("spring %+.0f mm  grip %.2f", 1000 * t.suspension[i], t.friction[i]), wx + 12, wy + 41, 14, dim);
    bar(wx + 12, wy + 60, 164, 8, 0.5f + t.suspension[i] / 0.2f, hex(0x7C8795), "");
  }
  // Accelerations on a circle of 1 g: forward is up, left is left. The ring is the road's grip.
  int cx = X + 500, cy = Y + 150, R = 78;
  DrawCircleLines(cx, cy, R, Fade(WHITE, 0.35f));
  DrawCircleLines(cx, cy, R * std::min(1.f, roadFriction(wx)), Fade(warn, 0.7f));
  DrawLine(cx - R, cy, cx + R, cy, Fade(WHITE, 0.15f));
  DrawLine(cx, cy - R, cx, cy + R, Fade(WHITE, 0.15f));
  DrawCircle(cx - int(t.ay / 9.81f * R), cy - int(t.ax / 9.81f * R), 5, WHITE);
  DrawText(TextFormat("%+.2f g along", t.ax / 9.81f), cx - 70, cy + R + 8, 14, WHITE);
  DrawText(TextFormat("%+.2f g across", t.ay / 9.81f), cx - 70, cy + R + 26, 14, WHITE);
  DrawText(TextFormat("pitch %+.1f  roll %+.1f deg", t.pitch * 57.2958f, t.roll * 57.2958f), cx - 90, cy + R + 48, 14, dim);
  DrawText(TextFormat("yaw %+.1f deg/s  slide %+.1f deg", t.yawRate * 57.2958f, t.sideslip * 57.2958f), cx - 90, cy + R + 66, 14, dim);
}

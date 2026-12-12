// Guide step 9: "Inspect the first layer's 24 feature maps on a real frame; several should
// light up on lane lines." Writes the frame and conv1's 24 maps (each scaled to its own max)
// to one PNG.
#include <algorithm>
#include <cstdio>
#include <string>
#include <vector>
#include "dataset.hpp"
#include "heat.hpp"
#include "net.hpp"

int runFeatures(const char* ckpt, const char* rec, int frame, const char* out) {
  std::vector<Record> recs;
  if (!loadDrive(rec, recs) || recs.empty()) {
    std::printf("can't read %s\n", rec);
    return 1;
  }
  frame = std::clamp(frame, 0, (int)recs.size() - 1);
  Net<float> net;
  net.resize(1);
  if (!net.load(ckpt)) {
    std::printf("can't load %s\n", ckpt);
    return 1;
  }
  net.setSample(0, recs[frame], pastImage(recs, frame, net.gap));
  net.forward();
  const Record& r = recs[frame];

  SetTraceLogLevel(LOG_WARNING);
  SetConfigFlags(FLAG_WINDOW_HIDDEN);
  InitWindow(64, 64, "fsdsim features");  // for the font
  const int S = 4, M = 32 * S, gap = 10, cols = 6, rows = 4;
  const int left = 64 * 5 + 3 * gap, W = left + cols * (M + gap) + gap, H = std::max(64 * 5 + 130, rows * (M + gap + 18) + 60);
  Image img = GenImageColor(W, H, Color{24, 26, 30, 255});
  for (int y = 0; y < 64; ++y)  // the input, 5x
    for (int x = 0; x < 64; ++x) {
      const uint8_t* p = &r.img[(y * 64 + x) * 3];
      ImageDrawRectangle(&img, gap + x * 5, 40 + y * 5, 5, 5, Color{p[0], p[1], p[2], 255});
    }
  ImageDrawText(&img, "input: wide over narrow", gap, 12, 20, WHITE);
  const int ty = 40 + 64 * 5 + 10;
  ImageDrawText(&img, TextFormat("%.1f mph, next turn %s", r.speed * 2.237f,
                                 r.turn == 0 ? "left" : r.turn == 1 ? "straight" : "right"),
                gap, ty, 20, Fade(WHITE, 0.8f));
  ImageDrawText(&img, TextFormat("rules:   %+.3f rad  %+.2f m/s2", r.steer, r.pedal), gap, ty + 26, 20, Fade(WHITE, 0.8f));
  ImageDrawText(&img, TextFormat("network: %+.3f rad  %+.2f m/s2", net.out()[0] * Net<float>::STEER_SCALE,
                                 net.out()[1] * Net<float>::PEDAL_SCALE),
                gap, ty + 52, 20, Fade(WHITE, 0.8f));
  const std::vector<float>& a = net.act[0];  // 32 x 32 x 24, after ReLU
  for (int f = 0; f < 24; ++f) {
    float mx = 1e-6f;
    for (int i = 0; i < 32 * 32; ++i) mx = std::max(mx, a[i * 24 + f]);
    int ox = left + (f % cols) * (M + gap), oy = 40 + (f / cols) * (M + gap + 18);
    for (int y = 0; y < 32; ++y)
      for (int x = 0; x < 32; ++x) ImageDrawRectangle(&img, ox + x * S, oy + y * S, S, S, heatColor(a[(y * 32 + x) * 24 + f] / mx));
    ImageDrawText(&img, TextFormat("conv1 #%d", f + 1), ox, oy + M + 2, 10, Fade(WHITE, 0.7f));
  }
  ImageDrawText(&img, TextFormat("conv1's 24 feature maps (each scaled to its own max) - %s", ckpt), left, 12, 20, WHITE);
  bool ok = ExportImage(img, out);
  UnloadImage(img);
  CloseWindow();
  std::printf("%s %s\n", ok ? "wrote" : "couldn't write", out);
  return ok ? 0 : 1;
}

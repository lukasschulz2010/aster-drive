#pragma once
// The heat colour map (feature maps, saliency) and the saliency overlay on a camera frame.
#include <algorithm>
#include <cmath>
#include <cstdint>
#include "render.hpp"

inline Color heatColor(float v) {  // black -> purple -> orange -> pale yellow
  v = std::clamp(v, 0.f, 1.f);
  const float stops[4][3] = {{0, 0, 0}, {120, 28, 109}, {237, 105, 37}, {252, 255, 164}};
  float x = v * 3;
  int i = std::min(2, int(x));
  float f = x - i;
  return Color{(unsigned char)(stops[i][0] + f * (stops[i + 1][0] - stops[i][0])),
               (unsigned char)(stops[i][1] + f * (stops[i + 1][1] - stops[i][1])),
               (unsigned char)(stops[i][2] + f * (stops[i + 1][2] - stops[i][2])), 255};
}

// The frame turned to dim grey, with the heat (0..1) painted over it where it is strong.
inline void overlayHeat(const uint8_t* rgb, const float* heat, int n, uint8_t* rgba) {
  for (int i = 0; i < n; ++i) {
    float grey = (0.30f * rgb[i * 3] + 0.59f * rgb[i * 3 + 1] + 0.11f * rgb[i * 3 + 2]) * 0.5f;
    float a = std::clamp(heat[i], 0.f, 1.f);
    a = std::sqrt(a) * a;  // keep the weak half faint
    Color c = heatColor(heat[i]);
    rgba[i * 4 + 0] = uint8_t(grey + a * (c.r - grey));
    rgba[i * 4 + 1] = uint8_t(grey + a * (c.g - grey));
    rgba[i * 4 + 2] = uint8_t(grey + a * (c.b - grey));
    rgba[i * 4 + 3] = 255;
  }
}

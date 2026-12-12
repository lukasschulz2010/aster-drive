#pragma once
// Guide step 10: where is the network looking? Saliency is backprop taken one layer further,
// to the pixels: how much would steering (or pedal) change if this pixel changed slightly?
#include <algorithm>
#include <cmath>
#include <random>
#include <vector>
#include "net.hpp"

// For sample 0 of the last forward(): heat[i] = |d output / d pixel i|, largest of the three
// colour channels. out 0 is steering, 1 is pedal.
//
// samples > 1 is SmoothGrad (Smilkov et al., 2017): the same map averaged over copies of the
// frame with a little noise added (sigma in input units, where pixels run -1..1). A ReLU
// network's raw gradient is speckled; the average keeps the hot spots and drops the speckle.
// The noise is the same on every call, so a live view doesn't flicker. Either way the
// forward pass for the clean frame is left in place, so net.out() still holds its answer.
inline void saliency(Net<float>& net, int out, float* heat, int samples = 1, float sigma = 0.2f) {
  const int P = net.pix(), C = net.inC(), n = Net<float>::IMG * Net<float>::IMG;
  std::fill(heat, heat + n, 0.f);
  std::vector<float> clean(net.img.begin(), net.img.begin() + P);
  std::mt19937 rng(12345);
  std::normal_distribution<float> noise(0.f, sigma);
  for (int k = 0; k < samples; ++k) {
    if (samples > 1) {
      for (int i = 0; i < P; ++i) net.img[i] = clean[i] + noise(rng);
      net.forward();
    }
    net.dOut.assign(size_t(net.B) * Net<float>::OUT, 0.f);
    net.dOut[out] = 1.f;
    net.backward(true);
    const float* g = net.dImg.data();
    for (int i = 0; i < n; ++i) {  // the strongest channel; with two frames, either frame's
      float m = 0;
      for (int c = 0; c < C; ++c) m = std::max(m, std::fabs(g[i * C + c]));
      heat[i] += m / samples;
    }
  }
  if (samples > 1) {
    std::copy(clean.begin(), clean.end(), net.img.begin());
    net.forward();
  }
}

// The 5x5 stride-2 convolutions give pixels 4, 6 or 9 kernel taps by where they sit, which
// stamps a fixed grid on any input gradient; noise can't average it away. A 3x3 box blur
// inside each camera's half (never across the seam at row 32) removes it.
inline void blurHeat(float* heat) {
  constexpr int W = Net<float>::IMG, H = W / 2;
  std::vector<float> src(heat, heat + W * W);
  for (int half = 0; half < 2; ++half)
    for (int y = 0; y < H; ++y)
      for (int x = 0; x < W; ++x) {
        float sum = 0;
        int n = 0;
        for (int dy = -1; dy <= 1; ++dy)
          for (int dx = -1; dx <= 1; ++dx) {
            int yy = y + dy, xx = x + dx;
            if (yy < 0 || yy >= H || xx < 0 || xx >= W) continue;
            sum += src[(half * H + yy) * W + xx], ++n;
          }
        heat[(half * H + y) * W + x] = sum / n;
      }
}

// Scale to 0..1 from the median (0) to the 99.5th percentile (1): what stands out above the
// frame's background level lights up, and a few extreme pixels don't wash out the rest.
// Returns the raw gradient that maps to 1.
inline float normaliseHeat(float* heat, int n) {
  std::vector<float> c(heat, heat + n);
  size_t kTop = size_t(0.995 * (n - 1)), kMid = size_t(n / 2);
  std::nth_element(c.begin(), c.begin() + kTop, c.end());
  float top = c[kTop];
  std::nth_element(c.begin(), c.begin() + kMid, c.begin() + kTop);
  float mid = c[kMid], span = std::max(top - mid, 1e-12f);
  for (int i = 0; i < n; ++i) heat[i] = std::clamp((heat[i] - mid) / span, 0.f, 1.f);
  return top;
}

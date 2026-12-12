// Guide step 8: prove the network's backprop before trusting any training run.
//   fsdsim netinfo     the layer table; the weight count must match the guide
//   fsdsim gradcheck   nudge sampled weights and pixels, compare with backprop (double precision)
//   fsdsim overfit     drive the loss on 256 frames to near zero, and time it
#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <numeric>
#include <vector>
#include "dataset.hpp"
#include "gemm.hpp"
#include "math.hpp"
#include "net.hpp"

int runNetInfo(int frames) {
  Net<float> net(frames);
  std::printf("%-6s %-26s %-12s %9s\n", "layer", "operation", "output", "weights");
  std::printf("%-6s %-26s %-12s %9s\n", "input", frames > 1 ? "now and 0.3 s before, RGB" : "64x64 RGB, wide over narrow",
              frames > 1 ? "64x64x6" : "64x64x3", "");
  size_t convTotal = 0;
  for (auto& L : net.layers) {
    size_t n = L.nW() + L.F;
    char op[40], out[24];
    if (L.conv) {
      std::snprintf(op, sizeof op, "5x5, stride 2, pad 2, ReLU");
      std::snprintf(out, sizeof out, "%dx%dx%d", L.Ho(), L.Wo(), L.F);
      convTotal += n;
    } else {
      std::snprintf(op, sizeof op, "fully connected%s", L.relu ? ", ReLU" : ", linear");
      std::snprintf(out, sizeof out, "%d", L.F);
    }
    std::printf("%-6s %-26s %-12s %9zu%s\n", L.name, op, out, n,
                &L == &net.layers[Net<float>::NCONV] ? "   (1,024 + speed + turn one-hot 3 in)" : "");
  }
  std::printf("\nconv part %zu (the video's 143,572)   total %zu (guide: 174,972)\n", convTotal, net.size());
  if (frames > 1) std::printf("two frames: conv1 reads 6 channels, %d more weights\n", 5 * 5 * 3 * 24);
  std::printf("matrix multiply: %s\n", gemmBackend());
  if (frames > 1) return convTotal == 143572 + 1800 && net.size() == 174972 + 1800 ? 0 : 1;
  return convTotal == 143572 && net.size() == 174972 ? 0 : 1;
}

int runGradCheck(const std::string& data, int frames) {
  const int B = 4;
  Net<double> net(frames);
  net.init(1);
  net.resize(B);
  std::vector<double> t(B * 2);
  std::vector<Record> recs;
  bool real = sampleFrames(data, B, 1, 999, 7, recs);
  Rng rng(42);
  for (int i = 0; i < B; ++i) {
    if (real) {
      net.setSample(i, recs[i], recs[(i + 1) % B].img);  // two frames: another frame as "before"
      Net<double>::targets(recs[i], &t[i * 2]);
    } else {  // no dataset yet: random images and labels test the maths just as well
      for (int k = 0; k < net.pix(); ++k) net.img[size_t(i) * net.pix() + k] = rng.uniform(-1, 1);
      net.extra[i * 4] = rng.uniform(), net.extra[i * 4 + 1 + rng.below(3)] = 1;
      t[i * 2] = rng.uniform(-1, 1), t[i * 2 + 1] = rng.uniform(-1, 1);
    }
  }
  std::printf("gradient check: %d %s frames, %d input channels, double precision, central differences (h = 1e-5)\n\n",
              B, real ? "recorded" : "random", net.inC());
  net.forward();
  double L0 = net.loss(t.data());
  net.backward(true);
  const std::vector<double> bp = net.grads, bpImg = net.dImg;
  auto lossAt = [&] {
    net.forward();
    return net.loss(t.data());
  };
  const double h = 1e-5;
  int agree = 0, total = 0, zero = 0;
  double worst = 0;
  std::printf("loss %.6f\n%-6s %-12s %14s %14s %9s\n", L0, "layer", "which", "numeric", "backprop", "rel err");
  auto check = [&](const char* layer, const char* what, size_t idx, double& slot, double analytic) {
    double w0 = slot;
    slot = w0 + h;
    double up = lossAt();
    slot = w0 - h;
    double dn = lossAt();
    slot = w0;
    double num = (up - dn) / (2 * h);
    double rel = std::abs(num - analytic) / std::max(1e-10, std::abs(num) + std::abs(analytic));
    bool both0 = std::abs(num) < 1e-12 && std::abs(analytic) < 1e-12;
    ++total;
    agree += rel < 0.01;
    zero += both0;
    worst = std::max(worst, rel);
    char which[32];
    std::snprintf(which, sizeof which, "%s %zu", what, idx);
    std::printf("%-6s %-12s %+14.8f %+14.8f %9.2e%s\n", layer, which, num, analytic, rel,
                both0 ? "  (both zero: a ReLU on its path is off for all 4 frames)" : rel >= 0.01 ? "  <-- off" : "");
  };
  for (auto& L : net.layers)  // 7 weights and 1 bias per layer: 56 checks, as in the video
    for (int k = 0; k < 8; ++k) {
      size_t idx = k < 7 ? L.w + size_t(rng.below((int)L.nW())) : L.b + size_t(rng.below(L.F));
      check(L.name, k < 7 ? "w" : "bias", idx - (k < 7 ? L.w : L.b), net.params[idx], bp[idx]);
    }
  for (int k = 0; k < 8; ++k) {  // and the image itself: step 10's saliency maps need this gradient
    size_t idx = size_t(rng.below(B * net.pix()));
    check("image", "pixel", idx, net.img[idx], bpImg[idx]);
  }
  std::printf("\n%d of %d agree to under 1%% (%d of them both zero), worst %.2e\n", agree, total, zero, worst);
  bool ok = agree >= total - 2 && zero < total / 4;
  std::printf("%s\n", ok ? "PASS: backprop matches the numbers" : "FAIL: backprop disagrees; fix before training");
  return ok ? 0 : 1;
}

int runOverfit(const std::string& data, int steps) {
  const int N = 256, B = 64;
  std::vector<Record> recs;
  if (!sampleFrames(data, N, 1, 999, 11, recs)) {
    std::printf("need %d recorded training frames in %s (fsdsim record)\n", N, data.c_str());
    return 1;
  }
  Net<float> net;
  net.init(1);
  net.resize(B);
  Adam<float> opt;
  std::vector<float> t(N * 2), tb(B * 2);
  for (int i = 0; i < N; ++i) Net<float>::targets(recs[i], &t[i * 2]);
  double mean[2] = {0, 0}, base = 0;  // the best a constant can do
  for (int i = 0; i < N; ++i) mean[0] += t[i * 2] / N, mean[1] += t[i * 2 + 1] / N;
  for (int i = 0; i < N; ++i)
    base += (std::pow(t[i * 2] - mean[0], 2) + std::pow(t[i * 2 + 1] - mean[1], 2)) / (2.0 * N);

  std::vector<int> order(N);
  std::iota(order.begin(), order.end(), 0);
  auto setBatch = [&](const int* idx) {
    for (int i = 0; i < B; ++i) {
      net.setSample(i, recs[idx[i]]);
      tb[i * 2] = t[idx[i] * 2], tb[i * 2 + 1] = t[idx[i] * 2 + 1];
    }
  };
  auto fullLoss = [&] {
    double s = 0;
    for (int k = 0; k < N; k += B) {
      setBatch(&order[k]);
      net.forward();
      s += net.loss(tb.data());
    }
    return s * B / N;
  };
  std::printf("overfit: %d training frames, batch %d, Adam lr %.0e, %s\n", N, B, opt.lr, gemmBackend());
  std::printf("loss if it predicted the average label: %.4f\n\n", base);
  std::printf("%6s %7s %12s %12s\n", "step", "epoch", "batch loss", "all 256");
  std::printf("%6d %7d %12s %12.5f\n", 0, 0, "", fullLoss());
  Rng rng(5);
  double trainSec = 0;
  for (int step = 1; step <= steps; ++step) {
    int k = (step - 1) % (N / B);
    if (k == 0)  // reshuffle every epoch
      for (int i = N - 1; i > 0; --i) std::swap(order[i], order[rng.below(i + 1)]);
    auto t0 = std::chrono::steady_clock::now();
    setBatch(&order[k * B]);
    net.forward();
    float l = net.loss(tb.data());
    net.backward();
    opt.step(net);
    trainSec += std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count();
    if (step % 25 == 0 || step == 1) std::printf("%6d %7d %12.5f %12.5f\n", step, (step * B) / N, l, fullLoss());
  }
  double fin = fullLoss();
  // RMS error back in real units: loss = mean of the two squared scaled errors / 2.
  std::vector<double> se(2, 0);
  for (int k = 0; k < N; k += B) {
    setBatch(&order[k]);
    net.forward();
    for (int i = 0; i < B; ++i)
      for (int o = 0; o < 2; ++o) se[o] += std::pow(net.out()[i * 2 + o] - tb[i * 2 + o], 2) / N;
  }
  double perSample = trainSec / (double(steps) * B);
  std::printf("\nfinal loss %.5f = %.2f%% of the average-label loss\n", fin, 100 * fin / base);
  std::printf("RMS error: steer %.4f rad, pedal %.3f m/s2\n", std::sqrt(se[0]) * Net<float>::STEER_SCALE,
              std::sqrt(se[1]) * Net<float>::PEDAL_SCALE);
  std::printf("speed: %.2f ms per frame forward + backward + Adam; one epoch of 60,000 frames ~ %.0f s\n",
              perSample * 1e3, perSample * 60000);
  bool ok = fin < 0.05 * base;
  std::printf("%s\n", ok ? "PASS: it can memorise a small set, so the plumbing works"
                         : "FAIL: it can't overfit 256 frames; something is broken");
  return ok ? 0 : 1;
}

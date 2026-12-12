#include "net.hpp"
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstring>
#include "dataset.hpp"
#include "gemm.hpp"
#include "math.hpp"

namespace {
// Copy every 5x5 window of a batch (B x H x W x C) into one row of `cols`:
// rows (b, oy, ox), columns (ky, kx, c). Windows hanging over the edge read zeros.
template <class T>
void im2col(const T* in, int B, int H, int W, int C, T* cols) {
  const int K = Net<T>::KS, S = Net<T>::STRIDE, P = Net<T>::PAD, Ho = H / S, Wo = W / S;
  const size_t rowLen = size_t(K) * K * C;
  for (int b = 0; b < B; ++b)
    for (int oy = 0; oy < Ho; ++oy)
      for (int ox = 0; ox < Wo; ++ox) {
        T* row = cols + ((size_t(b) * Ho + oy) * Wo + ox) * rowLen;
        // A window row's pixels lie side by side in the input as in the output: copy the part
        // inside the image in one go, zeros either side of it.
        const int x0 = ox * S - P, k0 = std::max(0, -x0), k1 = std::min(K, W - x0);
        for (int ky = 0; ky < K; ++ky, row += K * C) {
          int y = oy * S + ky - P;
          if (y < 0 || y >= H) {
            std::fill(row, row + K * C, T(0));
            continue;
          }
          std::fill(row, row + k0 * C, T(0));
          std::memcpy(row + k0 * C, in + ((size_t(b) * H + y) * W + x0 + k0) * C, size_t(k1 - k0) * C * sizeof(T));
          std::fill(row + k1 * C, row + K * C, T(0));
        }
      }
}

// The reverse: scatter-add each row's gradient back onto the pixels its window covered.
template <class T>
void col2im(const T* cols, int B, int H, int W, int C, T* out) {
  const int K = Net<T>::KS, S = Net<T>::STRIDE, P = Net<T>::PAD, Ho = H / S, Wo = W / S;
  const size_t rowLen = size_t(K) * K * C;
  std::fill(out, out + size_t(B) * H * W * C, T(0));
  for (int b = 0; b < B; ++b)
    for (int oy = 0; oy < Ho; ++oy)
      for (int ox = 0; ox < Wo; ++ox) {
        const T* row = cols + ((size_t(b) * Ho + oy) * Wo + ox) * rowLen;
        const int x0 = ox * S - P, k0 = std::max(0, -x0), k1 = std::min(K, W - x0);
        for (int ky = 0; ky < K; ++ky, row += K * C) {
          int y = oy * S + ky - P;
          if (y < 0 || y >= H) continue;
          T* o = out + ((size_t(b) * H + y) * W + x0 + k0) * C;
          const T* r = row + k0 * C;
          for (int i = 0; i < (k1 - k0) * C; ++i) o[i] += r[i];
        }
      }
}

// out = rows x F: add the bias to every row, then ReLU if asked.
template <class T>
void biasRelu(T* out, size_t rows, int F, const T* bias, bool relu) {
  for (size_t r = 0; r < rows; ++r) {
    T* o = out + r * F;
    for (int f = 0; f < F; ++f) {
      T v = o[f] + bias[f];
      o[f] = relu && v < 0 ? T(0) : v;
    }
  }
}
}  // namespace

template <class T>
Net<T>::Net(int frames_, int gap_) : frames(frames_), gap(gap_) {
  size_t off = 0;
  auto add = [&](const char* name, bool conv, bool relu, int H, int W, int C, int F) {
    Layer L{name, conv, relu, H, W, C, F, 0, 0};
    L.w = off;
    off += L.nW();
    L.b = off;
    off += F;
    layers.push_back(L);
  };
  add("conv1", true, true, 64, 64, inC(), 24);
  add("conv2", true, true, 32, 32, 24, 36);
  add("conv3", true, true, 16, 16, 36, 48);
  add("conv4", true, true, 8, 8, 48, 64);
  add("fc1", false, true, 1, 1, FLAT + EXTRA, 30);
  add("fc2", false, true, 1, 1, 30, 16);
  add("fc3", false, false, 1, 1, 16, OUT);
  params.assign(off, T(0));
  grads.assign(off, T(0));
}

template <class T>
void Net<T>::init(uint64_t seed) {
  Rng rng(seed);
  std::fill(params.begin(), params.end(), T(0));
  for (auto& L : layers) {
    double sd = std::sqrt(2.0 / L.fanIn());
    for (size_t i = 0; i < L.nW(); ++i) {  // Box-Muller
      double u1 = 1.0 - rng.uniform(), u2 = rng.uniform();
      params[L.w + i] = T(sd * std::sqrt(-2.0 * std::log(u1)) * std::cos(2 * M_PI * u2));
    }
  }
}

template <class T>
void Net<T>::resize(int batch) {
  if (batch == B) return;
  B = batch;
  img.assign(size_t(B) * pix(), T(0));
  extra.assign(size_t(B) * EXTRA, T(0));
  act.resize(layers.size());
  cols.resize(NCONV);
  for (size_t i = 0; i < layers.size(); ++i) {
    const Layer& L = layers[i];
    act[i].assign(size_t(B) * L.Ho() * L.Wo() * L.F, T(0));
    if (L.conv) cols[i].assign(size_t(B) * L.Ho() * L.Wo() * L.fanIn(), T(0));
  }
  fcIn.assign(size_t(B) * (FLAT + EXTRA), T(0));
  dOut.assign(size_t(B) * OUT, T(0));
  // backward()'s scratch: two gradients in turn (the largest is the image's) and conv i's d cols
  size_t most = size_t(B) * pix(), colMost = 0;
  for (size_t i = 0; i < layers.size(); ++i) {
    const Layer& L = layers[i];
    most = std::max(most, size_t(B) * L.H * L.W * L.C);
    if (L.conv) colMost = std::max(colMost, size_t(B) * L.Ho() * L.Wo() * L.fanIn());
  }
  gradA.assign(most, T(0)), gradB.assign(most, T(0)), dCols.assign(colMost, T(0));
}

// LUT for setSample: a byte to [-1, 1], worked out exactly as before, once.
template <class T>
const T* byteScale() {
  static const T* lut = [] {
    static T t[256];
    for (int v = 0; v < 256; ++v) t[v] = T(v) / T(127.5) - T(1);
    return t;
  }();
  return lut;
}

template <class T>
void Net<T>::setSample(int i, const Record& r, const uint8_t* past) {
  const int C = inC();
  const uint8_t* before = past ? past : r.img;
  T* p = img.data() + size_t(i) * pix();
  const T* scale = byteScale<T>();
  for (int px = 0; px < IMG * IMG; ++px, p += C)  // pixels to [-1, 1]: now, then (two frames) before
    for (int c = 0; c < C; ++c) p[c] = scale[c < IMG_C ? r.img[px * IMG_C + c] : before[px * IMG_C + c - IMG_C]];
  T* e = extra.data() + size_t(i) * EXTRA;
  e[0] = T(r.speed / SPEED_SCALE);
  for (int k = 0; k < 3; ++k) e[1 + k] = r.turn == k ? T(1) : T(0);
}

template <class T>
void Net<T>::targets(const Record& r, T* t) {
  t[0] = T(r.steer / STEER_SCALE);
  t[1] = T(r.pedal / PEDAL_SCALE);
}

template <class T>
void Net<T>::forward() {
  const T* in = img.data();
  for (int i = 0; i < NCONV; ++i) {
    const Layer& L = layers[i];
    const int rows = B * L.Ho() * L.Wo();
    im2col(in, B, L.H, L.W, L.C, cols[i].data());
    gemm(false, false, rows, L.F, L.fanIn(), T(1), cols[i].data(), &params[L.w], T(0), act[i].data());
    biasRelu(act[i].data(), rows, L.F, &params[L.b], L.relu);
    in = act[i].data();
  }
  for (int b = 0; b < B; ++b) {  // flatten conv4 and append speed and the next turn
    T* row = fcIn.data() + size_t(b) * (FLAT + EXTRA);
    std::memcpy(row, in + size_t(b) * FLAT, FLAT * sizeof(T));
    std::memcpy(row + FLAT, extra.data() + size_t(b) * EXTRA, EXTRA * sizeof(T));
  }
  in = fcIn.data();
  for (size_t i = NCONV; i < layers.size(); ++i) {
    const Layer& L = layers[i];
    gemm(false, false, B, L.F, L.C, T(1), in, &params[L.w], T(0), act[i].data());
    biasRelu(act[i].data(), B, L.F, &params[L.b], L.relu);
    in = act[i].data();
  }
}

template <class T>
T Net<T>::loss(const T* t) {
  const T* y = out();
  T sum = 0;
  for (int i = 0; i < B * OUT; ++i) {
    T d = y[i] - t[i];
    sum += d * d;
    dOut[i] = d / T(B);  // d/dy of sum / (2B)
  }
  return sum / T(2 * B);
}

template <class T>
void Net<T>::backward(bool imageGrad) {
  std::fill(grads.begin(), grads.end(), T(0));
  T *delta = gradA.data(), *dIn = gradB.data();  // delta: d loss / d (this layer's output)
  size_t n = dOut.size();
  std::copy(dOut.begin(), dOut.end(), delta);
  for (int i = (int)layers.size() - 1; i >= 0; --i) {
    const Layer& L = layers[i];
    const int rows = B * L.Ho() * L.Wo();
    if (L.relu)  // through the ReLU: no gradient where it was clipped
      for (size_t k = 0; k < n; ++k)
        if (act[i][k] <= T(0)) delta[k] = T(0);
    for (int r = 0; r < rows; ++r)
      for (int f = 0; f < L.F; ++f) grads[L.b + f] += delta[size_t(r) * L.F + f];
    if (L.conv) {
      // dW = cols^T dZ;  d cols = dZ W^T, then col2im back onto the input pixels.
      gemm(true, false, L.fanIn(), L.F, rows, T(1), cols[i].data(), delta, T(0), &grads[L.w]);
      if (i == 0 && !imageGrad) break;
      gemm(false, true, rows, L.fanIn(), L.F, T(1), delta, &params[L.w], T(0), dCols.data());
      col2im(dCols.data(), B, L.H, L.W, L.C, dIn);
      n = size_t(B) * L.H * L.W * L.C;
    } else {
      const T* x = i == NCONV ? fcIn.data() : act[i - 1].data();
      gemm(true, false, L.C, L.F, B, T(1), x, delta, T(0), &grads[L.w]);
      gemm(false, true, B, L.C, L.F, T(1), delta, &params[L.w], T(0), dIn);
      n = size_t(B) * L.C;
      if (i == NCONV) {  // keep conv4's part; speed and turn are inputs, not learned
        for (int b = 1; b < B; ++b) std::memmove(dIn + size_t(b) * FLAT, dIn + size_t(b) * (FLAT + EXTRA), FLAT * sizeof(T));
        n = size_t(B) * FLAT;
      }
    }
    std::swap(delta, dIn);
  }
  if (imageGrad) dImg.assign(delta, delta + n);
}

// A one-frame net writes the step 8 format (FSDNET1), so older builds still read it. FSDNET2
// adds two int32s, frames and gap, before the weight count.
template <class T>
bool Net<T>::save(const std::string& path) const {
  std::FILE* f = std::fopen(path.c_str(), "wb");
  if (!f) return false;
  const bool two = frames != 1 || gap != 3;
  const char magic[8] = {'F', 'S', 'D', 'N', 'E', 'T', two ? '2' : '1', 0};
  const int32_t shape[2] = {frames, gap};
  uint64_t n = params.size();
  std::vector<float> w(params.begin(), params.end());
  bool ok = std::fwrite(magic, 8, 1, f) == 1 && (!two || std::fwrite(shape, sizeof shape, 1, f) == 1) &&
            std::fwrite(&n, 8, 1, f) == 1 && std::fwrite(w.data(), sizeof(float), n, f) == n;
  std::fclose(f);
  return ok;
}

template <class T>
bool Net<T>::load(const std::string& path) {
  std::FILE* f = std::fopen(path.c_str(), "rb");
  if (!f) return false;
  char magic[8];
  int32_t shape[2] = {1, 3};
  uint64_t n = 0;
  std::vector<float> w;
  bool ok = std::fread(magic, 8, 1, f) == 1 &&
            (!std::memcmp(magic, "FSDNET1", 8) ||
             (!std::memcmp(magic, "FSDNET2", 8) && std::fread(shape, sizeof shape, 1, f) == 1)) &&
            shape[0] >= 1 && shape[0] <= 2 && shape[1] >= 1;
  if (ok && (shape[0] != frames || shape[1] != gap)) {  // reshape to fit, keeping the batch size
    const int batch = B;
    *this = Net<T>(shape[0], shape[1]);
    if (batch > 0) resize(batch);
  }
  ok = ok && std::fread(&n, 8, 1, f) == 1 && n == params.size();
  if (ok) {
    w.resize(n);
    ok = std::fread(w.data(), sizeof(float), n, f) == n;
  }
  std::fclose(f);
  if (ok) std::copy(w.begin(), w.end(), params.begin());
  return ok;
}

template <class T>
void Adam<T>::step(Net<T>& net) {
  if (m.size() != net.params.size()) m.assign(net.params.size(), T(0)), v.assign(net.params.size(), T(0)), t = 0;
  ++t;
  const T c1 = T(1) - T(std::pow(double(b1), double(t))), c2 = T(1) - T(std::pow(double(b2), double(t)));
  for (size_t i = 0; i < m.size(); ++i) {
    T g = net.grads[i];
    m[i] = b1 * m[i] + (T(1) - b1) * g;
    v[i] = b2 * v[i] + (T(1) - b2) * g * g;
    net.params[i] -= lr * (m[i] / c1) / (std::sqrt(v[i] / c2) + eps);
  }
}

template struct Net<float>;
template struct Net<double>;
template struct Adam<float>;
template struct Adam<double>;

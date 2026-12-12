#pragma once
// Guide step 8: the network, written from scratch.
//
//   64x64x3 image -> conv 5x5/2 24 -> 36 -> 48 -> 64 (4x4x64) -> + speed, next turn (1,028)
//   -> fc 30 -> fc 16 -> 2 (steer, pedal)       174,972 weights, conv part 143,572 as in the video
//
// Two frames (`train --frames 2`): the frame from 0.3 s earlier rides along as 3 more input
// channels, so conv1 can see what moved and how fast: 64x64x6, 176,772 weights. A checkpoint
// says how many frames it takes, and loading one reshapes the network to match.
//
// Activations are channels-last (H x W x C) and batch-major, so each convolution is im2col and
// one matrix multiply, and its output matrix is the next layer's input as-is. T is float for
// training and double for the gradient check.
#include <cstdint>
#include <string>
#include <vector>

struct Record;

template <class T>
struct Net {
  static constexpr int IMG = 64, IMG_C = 3, FRAME = IMG * IMG * IMG_C;  // one camera frame
  int frames = 1;  // frames stacked into the input: now, then `gap` records (at 10 Hz) before
  int gap = 3;
  int inC() const { return IMG_C * frames; }
  int pix() const { return IMG * IMG * inC(); }
  static constexpr int KS = 5, STRIDE = 2, PAD = 2;  // every convolution
  static constexpr int FLAT = 4 * 4 * 64;            // conv4's output, flattened
  static constexpr int EXTRA = 4;                    // speed, then the next turn one-hot
  static constexpr int OUT = 2;                      // steer, pedal
  static constexpr int NCONV = 4;
  // Targets scaled to about +/-1 (guide step 8's start values).
  static constexpr float STEER_SCALE = 0.5f, PEDAL_SCALE = 4.f, SPEED_SCALE = 13.4f;

  struct Layer {
    const char* name;
    bool conv, relu;
    int H, W, C;  // input H x W x C (a fully connected layer: 1 x 1 x inputs)
    int F;        // filters, or units
    size_t w, b;  // where its weights and biases start in params
    int Ho() const { return conv ? H / STRIDE : 1; }
    int Wo() const { return conv ? W / STRIDE : 1; }
    int fanIn() const { return conv ? KS * KS * C : C; }
    size_t nW() const { return size_t(fanIn()) * F; }
  };
  std::vector<Layer> layers;
  std::vector<T> params, grads;

  // The current batch, and what forward() keeps for backward().
  int B = 0;
  std::vector<T> img, extra;               // B x 64x64x(3 x frames), B x 4
  std::vector<std::vector<T>> act, cols;   // act[i]: layer i's output; cols[i]: conv i's im2col
  std::vector<T> fcIn;                     // B x 1,028: conv4 flattened, then the extras
  std::vector<T> dOut, dImg;               // d loss / d outputs; d loss / d image (for saliency)
  std::vector<T> gradA, gradB, dCols;      // backward()'s scratch, sized by resize()

  explicit Net(int frames = 1, int gap = 3);
  size_t size() const { return params.size(); }
  void init(uint64_t seed);  // He initialisation (normal, sd sqrt(2 / fan-in)), biases zero
  void resize(int batch);
  // Fill row i of img and extra. past: the image `gap` records earlier, for a two-frame net
  // (null: none yet, so the frame stands in for itself, as at the start of a drive).
  void setSample(int i, const Record& r, const uint8_t* past = nullptr);
  static void targets(const Record& r, T* t);   // the two scaled labels
  void forward();
  const T* out() const { return act.back().data(); }  // B x 2, scaled
  T loss(const T* targets);  // mean squared error over the batch and both outputs; sets dOut
  void backward(bool imageGrad = false);
  bool save(const std::string& path) const;
  bool load(const std::string& path);  // takes the checkpoint's frames and gap (and keeps B)
};

template <class T>
struct Adam {
  std::vector<T> m, v;
  long t = 0;
  T lr = T(1e-3), b1 = T(0.9), b2 = T(0.999), eps = T(1e-8);
  void step(Net<T>& net);
};

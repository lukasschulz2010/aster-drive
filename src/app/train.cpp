// Guide step 9: train on the recorded frames, one checkpoint per epoch. Loss only says how well
// it copies the rules on frames the rules chose; `fsdsim judge` then lets every checkpoint drive.
#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <filesystem>
#include <sstream>
#include <string>
#include <vector>
#include "dataset.hpp"
#include "gemm.hpp"
#include "math.hpp"
#include "net.hpp"

namespace {
// `data` is one folder or several joined by commas (the city's and the courses' drives together).
bool loadSplit(const std::string& data, int lo, int hi, RecordSet& out, int& drives) {
  drives = 0;
  std::stringstream folders(data);
  std::string folder;
  while (std::getline(folders, folder, ','))
    for (auto& f : listDrives(folder)) {
      std::string stem = std::filesystem::path(f).stem().string();  // drive_0042, dagger1_0042 -> 42
      int s = std::atoi(stem.c_str() + stem.rfind('_') + 1);
      if (s < lo || s > hi) continue;
      if (!out.add(f)) return false;
      ++drives;
    }
  return true;
}

struct Eval {
  double mse = 0, steerRms = 0, pedalRms = 0;
};

// Mean squared error (scaled units) over every full batch, plus RMS errors in real units.
Eval evaluate(Net<float>& net, const RecordSet& set, int B) {
  Eval e;
  std::vector<float> t(B * 2);
  size_t n = 0;
  for (size_t k = 0; k + B <= set.size(); k += B) {
    for (int i = 0; i < B; ++i)
      net.setSample(i, set[k + i], pastImage(set, k + i, net.gap)), Net<float>::targets(set[k + i], &t[i * 2]);
    net.forward();
    e.mse += net.loss(t.data()) * B;
    for (int i = 0; i < B; ++i) {
      e.steerRms += std::pow(net.out()[i * 2] - t[i * 2], 2);
      e.pedalRms += std::pow(net.out()[i * 2 + 1] - t[i * 2 + 1], 2);
    }
    n += B;
  }
  e.mse /= std::max<size_t>(1, n);
  e.steerRms = std::sqrt(e.steerRms / std::max<size_t>(1, n)) * Net<float>::STEER_SCALE;
  e.pedalRms = std::sqrt(e.pedalRms / std::max<size_t>(1, n)) * Net<float>::PEDAL_SCALE;
  return e;
}
}  // namespace

// A frame where the rules pull away from (nearly) standing: under 1 m/s, pedal +1 m/s2 or more.
// Under 1% of what the rules record, so "stopped means stay" wins unless these count for more.
static bool pullingAway(const Record& r) { return r.speed < 1.f && r.pedal >= 1.f; }

int runTrain(const std::string& data, const std::string& out, int epochs, float lr, uint64_t seed, int oversample,
             int frames, int leftOver, const char* init) {
  RecordSet train, held;  // mapped from the files, not copied (see RecordSet)
  int nTrain = 0, nHeld = 0;
  auto t0 = std::chrono::steady_clock::now();
  if (!loadSplit(data, 1, 999, train, nTrain) || !loadSplit(data, 1000, 1999, held, nHeld) || train.empty()) {
    std::printf("no training drives in %s (fsdsim record --seeds 1-20)\n", data.c_str());
    return 1;
  }
  std::printf("training on %zu frames from %d drives; held out: %zu frames from %d validation drives (%.1f s to load)\n",
              train.size(), nTrain, held.size(), nHeld,
              std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count());
  if (held.empty()) std::puts("no validation drives: record seeds 1000+ to see held-out loss");

  std::error_code ec;
  std::filesystem::create_directories(out, ec);
  std::FILE* log = std::fopen((std::filesystem::path(out) / "log.csv").string().c_str(), "w");
  if (!log) {
    std::printf("can't write to %s\n", out.c_str());
    return 1;
  }
  std::fprintf(log, "epoch,train_mse,heldout_mse,heldout_steer_rms,heldout_pedal_rms,seconds\n");
  // Finer grain for plotting: mean training loss over every 25 batches.
  std::FILE* blog = std::fopen((std::filesystem::path(out) / "batches.csv").string().c_str(), "w");
  if (blog) std::fprintf(blog, "epoch,batch,frames_seen,train_mse_25\n");

  const int B = 64;
  Net<float> net(frames);
  if (frames > 1)
    std::printf("two frames: each frame with the one %d records (%.1f s) before it in the same drive\n", net.gap,
                net.gap / RECORD_HZ);
  net.init(seed);
  if (init) {  // start from another run's weights (fine-tuning) instead of from scratch
    const int wantFrames = net.frames;
    if (!net.load(init) || net.frames != wantFrames) {
      std::printf("can't start from %s (missing, or a different number of frames)\n", init);
      return 1;
    }
    std::printf("starting from %s\n", init);
  }
  net.resize(B);
  Adam<float> opt;
  opt.lr = lr;
  Rng rng(seed * 31 + 7);
  // Each epoch visits every frame once, pull-away frames `oversample` times, and left-turn frames
  // `leftOver` times (a frame that is both counts the larger).
  std::vector<uint32_t> order;
  size_t pulls = 0, lefts = 0;
  const std::vector<uint8_t> left = leftOver > 1 ? leftTurnFrames(train) : std::vector<uint8_t>(train.size(), 0);
  for (size_t i = 0; i < train.size(); ++i) {
    bool pull = pullingAway(train[i]);
    int k = std::max(pull ? std::max(1, oversample) : 1, left[i] ? leftOver : 1);
    pulls += pull && oversample > 1, lefts += left[i];
    for (int j = 0; j < k; ++j) order.push_back(uint32_t(i));
  }
  if (oversample > 1)
    std::printf("pull-away frames (under 1 m/s, pedal +1 or more): %zu of %zu, each seen %d times an epoch\n", pulls,
                train.size(), oversample);
  if (leftOver > 1)
    std::printf("left-turn frames (steering into a left, and up to %.0f m / %.0f s before): %zu of %zu, each seen %d times an epoch\n",
                LEFT_APPROACH_M, LEFT_APPROACH_S, lefts, train.size(), leftOver);
  std::vector<float> t(B * 2);
  const size_t batches = order.size() / B;

  Eval e0 = evaluate(net, held, B);
  std::printf("batch %d, Adam lr %.0e, %s, %zu batches per epoch -> %s\n\n", B, lr, gemmBackend(), batches,
              out.c_str());
  std::printf("%5s %11s %12s %14s %15s %7s\n", "epoch", "train MSE", "held-out MSE", "steer RMS rad", "pedal RMS m/s2",
              "sec");
  std::printf("%5d %11s %12.5f %14.4f %15.3f\n", 0, "", e0.mse, e0.steerRms, e0.pedalRms);
  for (int ep = 1; ep <= epochs; ++ep) {
    auto te = std::chrono::steady_clock::now();
    for (size_t i = order.size() - 1; i > 0; --i) std::swap(order[i], order[size_t(rng.uniform() * (i + 1)) % (i + 1)]);
    double sum = 0, window = 0;
    for (size_t b = 0; b < batches; ++b) {
      for (int i = 0; i < B; ++i) {
        const Record& r = train[order[b * B + i]];
        net.setSample(i, r, pastImage(train, order[b * B + i], net.gap));
        Net<float>::targets(r, &t[i * 2]);
      }
      net.forward();
      float l = net.loss(t.data());
      sum += l, window += l;
      net.backward();
      opt.step(net);
      if (blog && (b + 1) % 25 == 0) {
        std::fprintf(blog, "%d,%zu,%zu,%.6f\n", ep, b + 1, ((ep - 1) * batches + b + 1) * B, window / 25);
        window = 0;
      }
    }
    if (blog) std::fflush(blog);
    Eval e = evaluate(net, held, B);
    double sec = std::chrono::duration<double>(std::chrono::steady_clock::now() - te).count();
    char name[32];
    std::snprintf(name, sizeof name, "ckpt_%02d.bin", ep);
    net.save((std::filesystem::path(out) / name).string());
    std::printf("%5d %11.5f %12.5f %14.4f %15.3f %7.1f\n", ep, sum / batches, e.mse, e.steerRms, e.pedalRms, sec);
    std::fflush(stdout);
    std::fprintf(log, "%d,%.6f,%.6f,%.5f,%.4f,%.1f\n", ep, sum / batches, e.mse, e.steerRms, e.pedalRms, sec);
    std::fflush(log);
  }
  std::fclose(log);
  if (blog) std::fclose(blog);
  std::printf("\nnext: fsdsim judge %s   (lets every checkpoint drive; loss alone can't pick one)\n", out.c_str());
  return 0;
}

// `fsdsim predict`: one drive, frame by frame: what the rules did and what the network says.
int runPredict(const std::string& ckpt, const std::string& rec, const std::string& out) {
  std::vector<Record> recs;
  Net<float> net;
  if (!loadDrive(rec, recs) || recs.empty() || !(net.resize(64), net.load(ckpt))) {
    std::printf("can't read %s or %s\n", rec.c_str(), ckpt.c_str());
    return 1;
  }
  std::FILE* f = out == "-" ? stdout : std::fopen(out.c_str(), "w");
  if (!f) return 1;
  std::fprintf(f, "frame,speed,turn,shove,steer_label,pedal_label,steer_net,pedal_net\n");
  for (size_t k = 0; k < recs.size(); k += 64) {
    int n = int(std::min<size_t>(64, recs.size() - k));
    net.resize(n);
    for (int i = 0; i < n; ++i) net.setSample(i, recs[k + i], pastImage(recs, k + i, net.gap));
    net.forward();
    for (int i = 0; i < n; ++i) {
      const Record& r = recs[k + i];
      std::fprintf(f, "%zu,%.3f,%d,%d,%.5f,%.4f,%.5f,%.4f\n", k + i, r.speed, r.turn, r.shove, r.steer, r.pedal,
                   net.out()[i * 2] * Net<float>::STEER_SCALE, net.out()[i * 2 + 1] * Net<float>::PEDAL_SCALE);
    }
  }
  if (f != stdout) std::fclose(f);
  return 0;
}

// Guide step 7: the rules drive with both cameras rolling, and every 3-6 s the wheel gets a
// shove. Each sample pairs what the cameras saw with what the rules wanted to do about it.
#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <filesystem>
#include <vector>
#include "dataset.hpp"
#include "render.hpp"

int runRecord(int seedA, int seedB, float minutes, const char* outDir, int nNpc, int nPed) {
  if (seedB >= 2000) {
    std::puts("Seeds 2000+ are the final race: nothing may train on them. Pick training (1-999) or validation (1000-1099).");
    return 1;
  }
  std::error_code ec;
  std::filesystem::create_directories(outDir, ec);
  CameraRig rig;
  rig.open("fsdsim record");

  const int every = std::max(1, (int)std::lround(1.0 / (RECORD_HZ * World::DT)));  // 10 Hz: every other decision
  const int steps = int(minutes * 60 / World::DT);
  std::printf("recording seeds %d-%d, %.1f min each, %d cars, %d pedestrians -> %s\n\n", seedA, seedB, minutes, nNpc,
              nPed, outDir);
  std::printf("%6s %7s %7s %8s %7s %12s %8s\n", "seed", "frames", "km", "shoves", "interv", "offset p50", "sec");
  size_t allFrames = 0;
  double allKm = 0, allSec = 0;
  std::vector<float> allPeaks;
  for (int seed = seedA; seed <= seedB; ++seed) {
    auto t0 = std::chrono::steady_clock::now();
    World w;
    w.init(seed, nNpc, nPed, true, 6);
    Rng rng(uint64_t(seed) * 0x9E3779B97F4A7C15ull + 7);  // its own stream: shoves don't reshuffle traffic
    std::string path = drivePath(outDir, seed);
    std::FILE* f = std::fopen(path.c_str(), "wb");
    if (!f) {
      std::printf("can't write %s\n", path.c_str());
      break;
    }
    double nextShove = rng.uniform(SHOVE_GAP_MIN, SHOVE_GAP_MAX), shoveUntil = -1, watchUntil = -1;
    float shove = 0, peak = 0;
    int shoves = 0;
    std::vector<float> peaks;
    Record rec{};
    size_t frames = 0;
    for (int i = 0; i < steps; ++i) {
      // Shove only a moving car: steering a parked one pushes it nowhere.
      if (w.t >= nextShove && w.ego.car.v > 2.f) {
        shoveUntil = w.t + SHOVE_LEN;
        watchUntil = shoveUntil + 1.5;
        shove = rng.sign() * rng.uniform(SHOVE_MIN, SHOVE_MAX);
        nextShove = w.t + rng.uniform(SHOVE_GAP_MIN, SHOVE_GAP_MAX);
        peak = 0;
        ++shoves;
      }
      bool shoving = w.t < shoveUntil;
      w.ego.steerBias = shoving ? shove : 0.f;

      bool tick = i % every == 0;
      if (tick) {  // what the car sees, and knows, at the moment it decides
        rig.capture(w, rec.img);
        rec.speed = w.ego.car.v;
        rec.turn = (uint8_t)w.nextTurn();
        rec.drive = (uint16_t)seed;
        rec.shove = shoving ? (shove > 0 ? 1 : -1) : 0;
      }
      w.step();  // the rules decide (ego.cmd) and the car executes cmd + shove
      if (tick) {
        rec.steer = w.ego.cmd.steer;
        rec.pedal = w.ego.cmd.accel;
        std::fwrite(&rec, sizeof rec, 1, f);
        ++frames;
      }
      if (watchUntil > 0) {
        peak = std::max(peak, std::abs(w.ego.lat));
        if (w.t > watchUntil) peaks.push_back(peak), watchUntil = -1;
      }
    }
    std::fclose(f);
    double sec = std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count();
    std::sort(peaks.begin(), peaks.end());
    float p50 = peaks.empty() ? 0.f : peaks[peaks.size() / 2];
    std::printf("%6d %7zu %7.2f %8d %7d %10.2f m %8.1f%s\n", seed, frames, w.ego.odo / 1000, shoves, w.tracker.total(),
                p50, sec, conditionsNote(w).c_str());
    std::fflush(stdout);
    allFrames += frames, allKm += w.ego.odo / 1000, allSec += sec;
    allPeaks.insert(allPeaks.end(), peaks.begin(), peaks.end());
  }
  rig.close();
  std::sort(allPeaks.begin(), allPeaks.end());
  auto q = [&](float p) { return allPeaks.empty() ? 0.f : allPeaks[std::min(allPeaks.size() - 1, size_t(p * allPeaks.size()))]; };
  std::printf("\n%zu frames, %.1f km, %.0f MB, %.0f frames/s\n", allFrames, allKm, allFrames * sizeof(Record) / 1e6,
              allFrames / std::max(1e-9, allSec));
  std::printf("shoves pushed the car %.2f / %.2f / %.2f m off centre (10th / 50th / 90th percentile)\n", q(.1f), q(.5f),
              q(.9f));
  return 0;
}

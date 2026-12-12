// Guide step 11, DAgger (Ross, Gordon and Bagnell, 2011): the network drives, badly, while the
// rules ride along and label every frame with what they would have done. Its mistakes lead to
// states the rules never visit when they drive themselves (stopped 10 m short of a line, half a
// lane off, creeping at a green), and now those states come with the right answer.
// As in the video's round, each 50 ms the network's command is executed with probability
// `share` and the rules' otherwise; after a mistake the rules drive for 15 s, still recorded.
#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <filesystem>
#include <string>
#include "netdrive.hpp"

int runDagger(const char* ckpt, int seedA, int seedB, float minutes, const char* outDir, int round, float share,
              int nNpc, int nPed) {
  if (seedB >= 1000) {
    std::puts("DAgger trains on what it records: use training seeds (1-999), never validation or race seeds.");
    return 1;
  }
  std::error_code ec;
  std::filesystem::create_directories(outDir, ec);
  CameraRig rig;
  rig.open("fsdsim dagger");
  NetDriver drv;
  if (!drv.load(ckpt)) {
    std::printf("can't load checkpoint %s\n", ckpt);
    rig.close();
    return 1;
  }
  const int every = std::max(1, (int)std::lround(1.0 / (RECORD_HZ * World::DT)));  // 10 Hz
  const int steps = int(minutes * 60 / World::DT);
  std::printf("DAgger round %d: %s drives seeds %d-%d, %.1f min each, network share %.0f%% -> %s\n\n", round, ckpt,
              seedA, seedB, minutes, 100 * share, outDir);
  std::printf("%6s %7s %7s %8s %10s %6s %5s %10s %6s %8s\n", "seed", "frames", "km", "net %", "collision", "lane", "red",
              "hesitated", "stuck", "sec");
  size_t allFrames = 0;
  for (int seed = seedA; seed <= seedB; ++seed) {
    auto t0 = std::chrono::steady_clock::now();
    World w;
    w.init(seed, nNpc, nPed, true, 6);
    w.ego.external = true;
    Rng rng(uint64_t(seed) * 0x2545F4914F6CDD1Dull + 101 * round);  // own stream: traffic unchanged
    char name[64];
    std::snprintf(name, sizeof name, "dagger%d_%04d.rec", round, seed);
    std::string path = (std::filesystem::path(outDir) / name).string();
    std::FILE* f = std::fopen(path.c_str(), "wb");
    if (!f) {
      std::printf("can't write %s\n", path.c_str());
      break;
    }
    Record rec{};
    size_t frames = 0, netSteps = 0;
    for (int i = 0; i < steps; ++i) {
      bool tick = i % every == 0;
      bool takeover = w.tracker.expertDriving(w.t);
      if (!takeover) {
        w.ego.externalCmd = drv.decide(w, rig);  // looks through the cameras, into drv.rec
        if (tick) std::memcpy(rec.img, drv.rec.img, sizeof rec.img);
      } else if (drv.watch(w, rig)) {  // a two-frame net's look back, just before it drives again
        if (tick) std::memcpy(rec.img, drv.rec.img, sizeof rec.img);
      } else if (tick) {
        rig.capture(w, rec.img);
      }
      w.ego.useExpert = takeover || rng.uniform() >= share;
      netSteps += !w.ego.useExpert;
      if (tick) {
        rec.speed = w.ego.car.v;
        rec.turn = (uint8_t)w.nextTurn();
        rec.drive = (uint16_t)seed;
        rec.shove = 0;
      }
      w.step();  // the rules' answer for this moment lands in ego.expert
      if (tick) {
        rec.steer = w.ego.expert.steer;
        rec.pedal = w.ego.expert.accel;
        std::fwrite(&rec, sizeof rec, 1, f);
        ++frames;
      }
    }
    std::fclose(f);
    const int* c = w.tracker.counts;
    double sec = std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count();
    std::printf("%6d %7zu %7.2f %7.0f%% %10d %6d %5d %10d %6d %8.1f%s\n", seed, frames, w.ego.odo / 1000,
                100.0 * netSteps / steps, c[0], c[1], c[2], c[HESITATED], c[3], sec, conditionsNote(w).c_str());
    std::fflush(stdout);
    allFrames += frames;
  }
  rig.close();
  std::printf("\n%zu frames, %.0f MB\n", allFrames, allFrames * sizeof(Record) / 1e6);
  return 0;
}

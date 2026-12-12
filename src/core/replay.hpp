#pragma once
// Record and replay. A run is recorded as its inputs, not its pictures: the city's seed and
// set-up, then for every step who was driving and what they asked for. The world is
// deterministic, so stepping it again with the same inputs gives the same run exactly:
// every car, pedestrian, light, takeover and the dynamic car's whole state.
#include <cstdint>
#include <cstdio>
#include <string>
#include <vector>
#include "world.hpp"

struct RunStep {
  uint8_t flags = 0;    // bit 0 manual, bit 1 external (network), bit 2 useExpert
  uint8_t rules = 6;
  uint8_t weather = 0;  // index into the run's weather names
  float manualSteer = 0, manualAccel = 0, extSteer = 0, extAccel = 0, steerBias = 0;
};

struct Run {
  uint64_t seed = 1;
  int nNpc = 30, nPed = 40, rules = 6;
  std::string car;                    // "" for the kinematic car
  std::vector<std::string> weathers;  // every weather the run used, the first at the start
  std::vector<RunStep> steps;

  bool save(const std::string& path) const;
  bool load(const std::string& path);
  double seconds() const { return steps.size() * (double)World::DT; }
};

// Call before every World::step() of the run being recorded.
struct RunRecorder {
  Run run;
  void begin(const World& w, int nNpc, int nPed);
  void step(const World& w);
};

// start() builds the world the run began in; feed() sets the inputs of step i, after which
// the caller steps the world.
struct RunPlayer {
  Run run;
  size_t at = 0;
  void start(World& w);
  bool feed(World& w);  // false once the run is over
};

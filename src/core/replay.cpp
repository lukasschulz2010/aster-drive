#include "replay.hpp"
#include <cstring>

namespace {
const char MAGIC[8] = {'F', 'S', 'D', 'R', 'U', 'N', '1', 0};

void putString(FILE* f, const std::string& s) {
  uint32_t n = (uint32_t)s.size();
  std::fwrite(&n, 4, 1, f);
  std::fwrite(s.data(), 1, n, f);
}
bool getString(FILE* f, std::string& s) {
  uint32_t n = 0;
  if (std::fread(&n, 4, 1, f) != 1 || n > 4096) return false;
  s.resize(n);
  return std::fread(s.data(), 1, n, f) == n;
}
}  // namespace

bool Run::save(const std::string& path) const {
  FILE* f = std::fopen(path.c_str(), "wb");
  if (!f) return false;
  std::fwrite(MAGIC, 1, 8, f);
  int32_t head[3] = {nNpc, nPed, rules};
  std::fwrite(&seed, 8, 1, f);
  std::fwrite(head, 4, 3, f);
  putString(f, car);
  uint32_t nw = (uint32_t)weathers.size(), ns = (uint32_t)steps.size();
  std::fwrite(&nw, 4, 1, f);
  for (auto& w : weathers) putString(f, w);
  std::fwrite(&ns, 4, 1, f);
  for (const RunStep& s : steps) {
    std::fwrite(&s.flags, 1, 3, f);  // flags, rules, weather
    std::fwrite(&s.manualSteer, 4, 5, f);
  }
  return std::fclose(f) == 0;
}

bool Run::load(const std::string& path) {
  FILE* f = std::fopen(path.c_str(), "rb");
  if (!f) return false;
  char magic[8];
  int32_t head[3];
  uint32_t nw = 0, ns = 0;
  bool ok = std::fread(magic, 1, 8, f) == 8 && !std::memcmp(magic, MAGIC, 8) && std::fread(&seed, 8, 1, f) == 1 &&
            std::fread(head, 4, 3, f) == 3 && getString(f, car) && std::fread(&nw, 4, 1, f) == 1 && nw < 256;
  if (ok) {
    nNpc = head[0], nPed = head[1], rules = head[2];
    weathers.resize(nw);
    for (auto& w : weathers) ok = ok && getString(f, w);
  }
  ok = ok && std::fread(&ns, 4, 1, f) == 1;
  if (ok) {
    steps.resize(ns);
    for (RunStep& s : steps) ok = ok && std::fread(&s.flags, 1, 3, f) == 3 && std::fread(&s.manualSteer, 4, 5, f) == 5;
  }
  std::fclose(f);
  return ok;
}

void RunRecorder::begin(const World& w, int nNpc, int nPed) {
  run = Run{};
  run.seed = w.seed, run.nNpc = nNpc, run.nPed = nPed, run.rules = w.ego.rules;
  run.car = w.carPreset;
  run.weathers = {w.weather.name};
}

void RunRecorder::step(const World& w) {
  const Ego& e = w.ego;
  RunStep s;
  s.flags = uint8_t((e.manual ? 1 : 0) | (e.external ? 2 : 0) | (e.useExpert ? 4 : 0));
  s.rules = (uint8_t)e.rules;
  size_t k = 0;
  while (k < run.weathers.size() && run.weathers[k] != w.weather.name) ++k;
  if (k == run.weathers.size()) run.weathers.push_back(w.weather.name);
  s.weather = (uint8_t)k;
  s.manualSteer = e.manualCmd.steer, s.manualAccel = e.manualCmd.accel;
  s.extSteer = e.externalCmd.steer, s.extAccel = e.externalCmd.accel, s.steerBias = e.steerBias;
  run.steps.push_back(s);
}

void RunPlayer::start(World& w) {
  at = 0;
  w.carPreset = run.car;
  Weather wx;
  if (!run.weathers.empty()) weatherByName(run.weathers[0], wx);
  w.weather = wx;
  w.init(run.seed, run.nNpc, run.nPed, true, run.rules);
}

bool RunPlayer::feed(World& w) {
  if (at >= run.steps.size()) return false;
  const RunStep& s = run.steps[at++];
  Ego& e = w.ego;
  e.manual = s.flags & 1, e.external = s.flags & 2, e.useExpert = s.flags & 4;
  e.rules = s.rules;
  e.manualCmd = {s.manualSteer, s.manualAccel}, e.externalCmd = {s.extSteer, s.extAccel}, e.steerBias = s.steerBias;
  if (s.weather < run.weathers.size() && run.weathers[s.weather] != w.weather.name) {
    Weather wx;
    if (weatherByName(run.weathers[s.weather], wx)) w.setWeather(wx);
  }
  return true;
}

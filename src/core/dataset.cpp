#include "dataset.hpp"
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <filesystem>
#include <fcntl.h>
#include <sys/mman.h>
#include <unistd.h>
#include "math.hpp"

namespace fs = std::filesystem;

std::string drivePath(const std::string& dir, int seed) {
  char name[32];
  std::snprintf(name, sizeof name, "drive_%04d.rec", seed);
  return (fs::path(dir) / name).string();
}

std::vector<std::string> listDrives(const std::string& path) {
  std::vector<std::string> out;
  std::error_code ec;
  if (fs::is_regular_file(path, ec)) return {path};
  if (!fs::is_directory(path, ec)) return out;
  for (auto& e : fs::directory_iterator(path, ec))
    if (e.is_regular_file() && e.path().extension() == ".rec") out.push_back(e.path().string());
  std::sort(out.begin(), out.end());
  return out;
}

bool loadDrive(const std::string& path, std::vector<Record>& out) {
  out.clear();
  std::error_code ec;
  auto bytes = fs::file_size(path, ec);
  if (ec || bytes % sizeof(Record)) {
    std::fprintf(stderr, "%s: not a whole number of %zu-byte records\n", path.c_str(), sizeof(Record));
    return false;
  }
  out.resize(bytes / sizeof(Record));
  std::FILE* f = std::fopen(path.c_str(), "rb");
  if (!f) return false;
  size_t got = std::fread(out.data(), sizeof(Record), out.size(), f);
  std::fclose(f);
  return got == out.size();
}

RecordSet::~RecordSet() {
  for (auto& m : maps) munmap(m.first, m.second);
}

bool RecordSet::add(const std::string& path) {
  std::error_code ec;
  auto bytes = fs::file_size(path, ec);
  if (ec || bytes % sizeof(Record)) {
    std::fprintf(stderr, "%s: not a whole number of %zu-byte records\n", path.c_str(), sizeof(Record));
    return false;
  }
  if (bytes == 0) return true;
  int fd = open(path.c_str(), O_RDONLY);
  if (fd < 0) return false;
  void* p = mmap(nullptr, bytes, PROT_READ, MAP_PRIVATE, fd, 0);
  close(fd);
  if (p == MAP_FAILED) return false;
  maps.push_back({p, bytes});
  const Record* r = static_cast<const Record*>(p);
  for (size_t i = 0; i < bytes / sizeof(Record); ++i) at.push_back(r + i);
  return true;
}

namespace {
struct Stat {
  double n = 0, sum = 0, sq = 0, lo = 1e30, hi = -1e30;
  void add(double x) { n += 1, sum += x, sq += x * x, lo = std::min(lo, x), hi = std::max(hi, x); }
  double mean() const { return n ? sum / n : 0; }
  double sd() const { return n > 1 ? std::sqrt(std::max(0.0, sq / n - mean() * mean())) : 0; }
};
}  // namespace

int runDataCheck(const std::string& path) {
  auto files = listDrives(path);
  if (files.empty()) {
    std::printf("no .rec files at %s (record some with: fsdsim record)\n", path.c_str());
    return 1;
  }
  std::printf("%-16s %7s %6s %7s %7s %6s %6s %6s\n", "drive", "frames", "min", "stopped", "shoved", "left", "str", "right");
  std::vector<Record> recs;
  size_t total = 0, trainN = 0, valN = 0, raceN = 0, dupes = 0, flat = 0;
  int trainD = 0, valD = 0, raceD = 0;
  Stat steer, pedal, speed, pushedLeft, pushedRight, brightness;
  double bytes = 0;
  for (auto& f : files) {
    if (!loadDrive(f, recs)) return 1;
    bytes += double(recs.size()) * sizeof(Record);
    size_t stopped = 0, shoved = 0, turns[3] = {0, 0, 0};
    for (size_t i = 0; i < recs.size(); ++i) {
      const Record& r = recs[i];
      stopped += r.speed < 0.1f;
      shoved += r.shove != 0;
      turns[std::min<int>(r.turn, 2)]++;
      steer.add(r.steer), pedal.add(r.pedal), speed.add(r.speed);
      if (r.shove != 0 && r.speed > 2.f) (r.shove > 0 ? pushedLeft : pushedRight).add(r.steer);
      long sum = 0;
      int lo = 255, hi = 0;
      for (uint8_t v : r.img) sum += v, lo = std::min<int>(lo, v), hi = std::max<int>(hi, v);
      brightness.add(double(sum) / sizeof r.img);
      flat += hi - lo < 8;  // a blank frame means the renderer broke
      dupes += i && !std::memcmp(r.img, recs[i - 1].img, sizeof r.img);
    }
    int d = recs.empty() ? -1 : recs[0].drive;
    if (d >= 2000) raceD++, raceN += recs.size();
    else if (d >= 1000) valD++, valN += recs.size();
    else trainD++, trainN += recs.size();
    double n = std::max<size_t>(1, recs.size());
    std::printf("%-16s %7zu %6.1f %6.0f%% %6.0f%% %5.0f%% %5.0f%% %5.0f%%\n", fs::path(f).filename().c_str(), recs.size(),
                recs.size() / RECORD_HZ / 60, 100 * stopped / n, 100 * shoved / n, 100 * turns[0] / n,
                100 * turns[1] / n, 100 * turns[2] / n);
    total += recs.size();
  }
  std::printf("\n%zu frames (%.1f min) in %zu drives, %.0f MB\n", total, total / RECORD_HZ / 60, files.size(), bytes / 1e6);
  std::printf("  training drives (seeds 1-999):        %3d, %zu frames\n", trainD, trainN);
  std::printf("  validation drives (seeds 1000-1999):  %3d, %zu frames\n", valD, valN);
  if (raceD) std::printf("  WARNING: %d drives from the final-race seeds (2000+). Keep those unseen.\n", raceD);
  std::printf("\nlabels\n");
  std::printf("  steer  mean %+.3f  sd %.3f  range %+.2f to %+.2f rad\n", steer.mean(), steer.sd(), steer.lo, steer.hi);
  std::printf("  pedal  mean %+.2f  sd %.2f  range %+.2f to %+.2f m/s2\n", pedal.mean(), pedal.sd(), pedal.lo, pedal.hi);
  std::printf("  speed  mean %.1f m/s  max %.1f\n", speed.mean(), speed.hi);
  std::printf("\nrecovery: while the wheel is shoved, the rules should steer the other way\n");
  std::printf("  shoved left  (%5.0f frames): rules steer %+.3f rad on average  %s\n", pushedLeft.n, pushedLeft.mean(),
              pushedLeft.mean() < 0 ? "ok, to the right" : "WRONG WAY");
  std::printf("  shoved right (%5.0f frames): rules steer %+.3f rad on average  %s\n", pushedRight.n, pushedRight.mean(),
              pushedRight.mean() > 0 ? "ok, to the left" : "WRONG WAY");
  std::printf("\nimages\n  mean brightness %.0f/255, blank frames %zu, identical to the previous frame %.0f%%\n",
              brightness.mean(), flat, 100.0 * dupes / std::max<size_t>(1, total));
  bool ok = !flat && !raceD && pushedLeft.mean() < 0 && pushedRight.mean() > 0;
  std::printf("\n%s\n", ok ? "PASS: frames render, labels look sane, shoves show recoveries"
                           : "FAIL: see above");
  return ok ? 0 : 1;
}

bool sampleFrames(const std::string& path, int n, int lo, int hi, uint64_t seed, std::vector<Record>& out) {
  out.clear();
  std::vector<std::string> files;
  std::vector<size_t> counts;
  size_t total = 0;
  for (auto& f : listDrives(path)) {
    int s = std::atoi(fs::path(f).stem().string().c_str() + 6);  // drive_0042 -> 42
    std::error_code ec;
    size_t c = fs::file_size(f, ec) / sizeof(Record);
    if (ec || s < lo || s > hi || !c) continue;
    files.push_back(f), counts.push_back(c), total += c;
  }
  if (total < size_t(n)) return false;
  std::vector<size_t> pick;  // n distinct global frame numbers
  Rng rng(seed);
  while ((int)pick.size() < n) {
    size_t k = size_t(rng.uniform() * total) % total;
    if (std::find(pick.begin(), pick.end(), k) == pick.end()) pick.push_back(k);
  }
  std::sort(pick.begin(), pick.end());
  std::vector<Record> recs;
  size_t base = 0, j = 0;
  for (size_t d = 0; d < files.size() && j < pick.size(); base += counts[d], ++d) {
    if (pick[j] >= base + counts[d]) continue;
    if (!loadDrive(files[d], recs)) return false;
    for (; j < pick.size() && pick[j] < base + counts[d]; ++j) out.push_back(recs[pick[j] - base]);
  }
  Rng mix(seed + 1);  // shuffle, so drives aren't in order
  for (size_t i = out.size(); i > 1; --i) std::swap(out[i - 1], out[size_t(mix.uniform() * i) % i]);
  return true;
}

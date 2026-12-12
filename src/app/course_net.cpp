// Training on generated courses, the same way the city was learned (guide steps 7-11): the
// course driver drives with the cameras rolling (course-record), the network is trained on
// what it saw and did (train), checkpoints are judged by letting them drive validation
// courses (course-judge), and DAgger rounds let the network drive while the course driver
// labels every frame (course-dagger).
//
// Each seed brings its own course, car and weather (conditionsOf: domain randomization), so
// a data set is a mix of highway, city streets, mountain roads and trails, four cars, and
// everything from a dry noon to rain at night. Seeds as in the city: training 1-999,
// validation 1000-1099, the final race 2000+ (nothing here touches those).
#include <spawn.h>
#include <sys/wait.h>
#include <fcntl.h>
#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <deque>
#include <filesystem>
#include <fstream>
#include <map>
#include <string>
#include <thread>
#include <vector>
#include "netdrive.hpp"

extern char** environ;
namespace fs = std::filesystem;

namespace {
constexpr double TIME_LIMIT = 900;  // s on one course

// Several copies of this program, each on a share of the seeds (parallel instances). Each one
// writes its own files; their tables go to stdout as they come. False if one couldn't start.
bool spawnShares(const char* self, std::vector<std::string> args, int seedA, int seedB, int jobs) {
  const int n = seedB - seedA + 1;
  jobs = std::max(1, std::min(jobs, n));
  std::vector<pid_t> pids;
  for (int j = 0; j < jobs; ++j) {
    int a = seedA + n * j / jobs, b = seedA + n * (j + 1) / jobs - 1;
    if (a > b) continue;
    std::vector<std::string> all = {self};
    all.insert(all.end(), args.begin(), args.end());
    all.push_back("--seeds"), all.push_back(std::to_string(a) + "-" + std::to_string(b));
    all.push_back("--jobs"), all.push_back("1");
    std::vector<char*> argv;
    for (std::string& s : all) argv.push_back(s.data());
    argv.push_back(nullptr);
    pid_t pid;
    if (posix_spawn(&pid, self, nullptr, nullptr, argv.data(), environ) != 0) return false;
    pids.push_back(pid);
  }
  for (pid_t p : pids) {
    int status = 0;
    waitpid(p, &status, 0);
  }
  return true;
}

bool openCameras(CameraRig& rig, const char* title) { return rig.open(title); }

void closeCameras(CameraRig& rig, CourseScene& scene) {
  scene.unload();
  unloadSight();
  rig.close();
}

// One course, set up as its seed says (or with the kind, car and weather given).
void setUp(CourseWorld& w, int seed, float km, const CourseConditions& c) {
  w.init({c.kind, (uint64_t)seed, km * 1000}, c.car, c.weather);
}

std::string shortWeather(const Weather& wx) { return wx.name.size() > 10 ? wx.name.substr(0, 10) : wx.name; }

std::string zoneName(uint8_t z) {
  static const char* n[] = {"bridge", "tunnel", "works", "damaged", "unmarked", "unpaved", "ramp"};
  std::string s;
  for (int b = 0; b < 7; ++b)
    if (z >> b & 1) s += (s.empty() ? "" : "+") + std::string(n[b]);
  return s.empty() ? "open road" : s;
}
}  // namespace

// ------------------------------------------------------------------------------ recording

int runCourseRecord(const char* self, int seedA, int seedB, float km, const char* outDir, int jobs) {
  if (seedB >= 2000) {
    std::puts("Seeds 2000+ are the final race: nothing may train on them.");
    return 1;
  }
  std::error_code ec;
  fs::create_directories(outDir, ec);
  if (jobs > 1) {
    std::printf("recording courses %d-%d in %d processes -> %s\n", seedA, seedB, jobs, outDir);
    std::fflush(stdout);
    char kmArg[16];
    std::snprintf(kmArg, sizeof kmArg, "%g", km);
    return spawnShares(self, {"course-record", "--out", outDir, "--km", kmArg}, seedA, seedB, jobs) ? 0 : 1;
  }
  CameraRig rig;
  CourseScene scene;
  if (!openCameras(rig, "fsdsim course-record")) return 1;
  const int every = std::max(1, (int)std::lround(1.0 / (RECORD_HZ * CourseWorld::DT)));
  for (int seed = seedA; seed <= seedB; ++seed) {
    auto t0 = std::chrono::steady_clock::now();
    CourseConditions cond = conditionsOf(seed);
    CourseWorld w;
    setUp(w, seed, km, cond);
    scene.build(*w.course, w.weather);
    Rng rng(uint64_t(seed) * 0x9E3779B97F4A7C15ull + 11);  // shoves: their own stream
    char name[64];
    std::snprintf(name, sizeof name, "course_%04d.rec", seed);
    std::FILE* f = std::fopen((fs::path(outDir) / name).string().c_str(), "wb");
    if (!f) {
      std::printf("can't write to %s\n", outDir);
      break;
    }
    // Shoves as in the city, scaled to keep the sideways jolt about the same at speed
    // ((11 m/s / v)^2) and on slippery ground (mu / 0.7).
    double nextShove = rng.uniform(SHOVE_GAP_MIN, SHOVE_GAP_MAX), shoveUntil = -1;
    float shove = 0;
    Record rec{};
    size_t frames = 0;
    int shoves = 0;
    for (long i = 0; !w.finished && w.t < TIME_LIMIT; ++i) {
      if (w.t >= nextShove && w.car.v > 2.f) {
        float scale = std::min(1.f, std::pow(11.f / w.car.v, 2.f)) * std::min(1.f, w.plan.mu / 0.7f);
        shove = rng.sign() * rng.uniform(SHOVE_MIN, SHOVE_MAX) * scale;
        shoveUntil = w.t + SHOVE_LEN, nextShove = w.t + rng.uniform(SHOVE_GAP_MIN, SHOVE_GAP_MAX);
        ++shoves;
      }
      const bool shoving = w.t < shoveUntil;
      w.steerBias = shoving ? shove : 0.f;
      const bool tick = i % every == 0;
      if (tick) {
        captureCourse(rig, w, scene, rec.img);
        rec.speed = w.car.v, rec.turn = 1, rec.drive = (uint16_t)seed;
        rec.shove = shoving ? (shove > 0 ? 1 : -1) : 0;
      }
      w.step();  // the course driver's answer for this moment is w.expert
      if (tick) {
        rec.steer = w.expert.steer, rec.pedal = w.expert.accel;
        std::fwrite(&rec, sizeof rec, 1, f);
        ++frames;
      }
    }
    std::fclose(f);
    double sec = std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count();
    std::printf("%5d %-9s %-9s %-10s %6zu frames %5.2f km %3d shoves %2d events%s %5.0f s\n", seed, courseKindName(cond.kind), cond.car.c_str(),
                shortWeather(w.weather).c_str(), frames, w.odo / 1000, shoves, w.total(), w.refused.empty() ? "" : " (stopped: too steep)", sec);
    std::fflush(stdout);
  }
  closeCameras(rig, scene);
  return 0;
}

// --------------------------------------------------------------------------------- DAgger

int runCourseDagger(const char* self, const char* ckpt, int seedA, int seedB, float km, const char* outDir, int round, float share,
                    int jobs) {
  if (seedB >= 1000) {
    std::puts("DAgger trains on what it records: use training seeds (1-999), never validation or race seeds.");
    return 1;
  }
  std::error_code ec;
  fs::create_directories(outDir, ec);
  if (jobs > 1) {
    std::printf("DAgger round %d on courses %d-%d in %d processes: %s drives %.0f%% -> %s\n", round, seedA, seedB, jobs, ckpt, 100 * share,
                outDir);
    std::fflush(stdout);
    char kmArg[16], roundArg[16], shareArg[16];
    std::snprintf(kmArg, sizeof kmArg, "%g", km), std::snprintf(roundArg, sizeof roundArg, "%d", round);
    std::snprintf(shareArg, sizeof shareArg, "%g", share);
    return spawnShares(self, {"course-dagger", ckpt, "--out", outDir, "--km", kmArg, "--round", roundArg, "--share", shareArg}, seedA, seedB,
                       jobs)
               ? 0
               : 1;
  }
  CameraRig rig;
  CourseScene scene;
  if (!openCameras(rig, "fsdsim course-dagger")) return 1;
  NetDriver drv;
  if (!drv.load(ckpt)) {
    std::printf("can't load checkpoint %s\n", ckpt);
    closeCameras(rig, scene);
    return 1;
  }
  const int every = std::max(1, (int)std::lround(1.0 / (RECORD_HZ * CourseWorld::DT)));
  for (int seed = seedA; seed <= seedB; ++seed) {
    auto t0 = std::chrono::steady_clock::now();
    CourseConditions cond = conditionsOf(seed);
    CourseWorld w;
    setUp(w, seed, km, cond);
    w.external = true;
    scene.build(*w.course, w.weather);
    Rng rng(uint64_t(seed) * 0x2545F4914F6CDD1Dull + 101 * round);
    char name[64];
    std::snprintf(name, sizeof name, "cdagger%d_%04d.rec", round, seed);
    std::FILE* f = std::fopen((fs::path(outDir) / name).string().c_str(), "wb");
    if (!f) {
      std::printf("can't write to %s\n", outDir);
      break;
    }
    Record rec{};
    size_t frames = 0, netSteps = 0, steps = 0;
    for (long i = 0; !w.finished && w.t < TIME_LIMIT; ++i, ++steps) {
      const bool tick = i % every == 0;
      if (w.netDriving()) {
        w.externalCmd = drv.decide(w, rig, scene);
        if (tick) std::memcpy(rec.img, drv.rec.img, sizeof rec.img);
      } else if (drv.watch(w, rig, scene)) {
        if (tick) std::memcpy(rec.img, drv.rec.img, sizeof rec.img);
      } else if (tick) {
        captureCourse(rig, w, scene, rec.img);
      }
      w.useExpert = rng.uniform() >= share;
      netSteps += w.netDriving() && !w.useExpert;
      if (tick) rec.speed = w.car.v, rec.turn = 1, rec.drive = (uint16_t)seed, rec.shove = 0;
      w.step();
      if (tick) {
        rec.steer = w.expert.steer, rec.pedal = w.expert.accel;
        std::fwrite(&rec, sizeof rec, 1, f);
        ++frames;
      }
    }
    std::fclose(f);
    double sec = std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count();
    std::printf("%5d %-9s %-9s %-10s %6zu frames %5.2f km  net %3.0f%%  %2d takeovers %5.0f s\n", seed, courseKindName(cond.kind),
                cond.car.c_str(), shortWeather(w.weather).c_str(), frames, w.odo / 1000, 100.0 * netSteps / std::max<size_t>(1, steps),
                w.takeovers, sec);
    std::fflush(stdout);
  }
  closeCameras(rig, scene);
  return 0;
}

// ----------------------------------------------------------------- the network on courses

// Validation: the network drives each course; after each of its mistakes the course driver
// takes over for 15 s ("takeover"), as the rules do in the city. With `mix`, each seed brings
// its own kind, car and weather; otherwise they are the ones given.
int runCourseNetEval(const char* ckpt, int seedA, int seedB, float km, bool mix, const std::string& kinds, const std::string& car,
                     const Weather& wx, bool log) {
  if (seedB >= 2000 && seedA < 2000) {
    std::puts("Don't mix final-race seeds (2000+) with others.");
    return 1;
  }
  CourseKind fixedKind = CourseKind::Highway;
  if (!mix && !courseKindByName(kinds, fixedKind)) {
    std::printf("give --mix, or one --kind (highway, urban, suburban, rural, mountain, offroad)\n");
    return 1;
  }
  CameraRig rig;
  CourseScene scene;
  if (!openCameras(rig, "fsdsim course eval")) return 1;
  NetDriver drv;
  if (!drv.load(ckpt)) {
    std::printf("can't load checkpoint %s\n", ckpt);
    closeCameras(rig, scene);
    return 1;
  }
  std::printf("network %s on courses %d-%d, %.1f km each, %s\n\n", ckpt, seedA, seedB, km, mix ? "each seed's own course, car and weather" : "fixed");
  std::printf("%5s %-9s %-9s %-10s %6s %5s %4s %4s %4s %4s %4s %4s %4s %6s %5s\n", "seed", "course", "car", "weather", "km", "min", "take",
              "coll", "lane", "off", "roll", "stck", "hes", "net %", "sec");
  int take = 0, stopped = 0, tot[CE_KINDS] = {};
  double kmAll = 0, minAll = 0, share = 0;
  for (int seed = seedA; seed <= seedB; ++seed) {
    auto t0 = std::chrono::steady_clock::now();
    CourseConditions c = mix ? conditionsOf(seed) : CourseConditions{fixedKind, car, wx};
    CourseWorld w;
    setUp(w, seed, km, c);
    w.external = true;
    scene.build(*w.course, w.weather);
    long steps = 0, netSteps = 0;
    int k[CE_KINDS] = {};  // what went wrong while the network drove (not the course driver's recoveries)
    while (!w.finished && w.t < TIME_LIMIT) {
      if (w.netDriving()) {
        w.externalCmd = drv.decide(w, rig, scene);
        ++netSteps;
      } else {
        drv.watch(w, rig, scene);
      }
      ++steps;
      size_t logged = w.log.size();
      bool netDrove = w.netDriving();
      const float vWas = w.car.v;  // the event resets the car: keep the speed it had
      w.step();
      if (netDrove)
        for (size_t e = logged; e < w.log.size(); ++e) k[w.log[e].kind] += 1;
      if (log && w.log.size() > logged && netDrove) {
        const CourseEvent& e = w.log.back();
        CoursePoint p = w.course->at(e.s);
        std::printf("TAKEOVER seed=%d %s t=%.1f s=%.0f kind=%s %s on=%s grade=%+.0f%% curve_r=%.0f v=%.1f\n", seed, courseKindName(c.kind), e.t,
                    e.s, courseEventName(e.kind), e.what.c_str(), surfaceName(p.surface), p.grade * 100,
                    std::abs(p.curvature) > 1e-4f ? 1 / std::abs(p.curvature) : 0.f, vWas);
      }
    }
    double sec = std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count();
    std::printf("%5d %-9s %-9s %-10s %6.2f %5.1f %4d %4d %4d %4d %4d %4d %4d %5.0f%% %5.0f%s\n", seed, courseKindName(c.kind), w.carPreset.c_str(),
                shortWeather(w.weather).c_str(), w.odo / 1000, w.t / 60, w.takeovers, k[CE_COLLISION], k[CE_LANE], k[CE_OFF_ROAD], k[CE_ROLLOVER],
                k[CE_STUCK], k[CE_HESITATED], 100.0 * netSteps / std::max(1L, steps), sec,
                !w.refused.empty() ? "  stopped: too steep" : w.abandoned ? "  abandoned" : w.finished ? "" : "  out of time");
    std::fflush(stdout);
    take += w.takeovers, stopped += !w.refused.empty(), kmAll += w.odo / 1000, minAll += w.t / 60;
    share += double(netSteps) / std::max(1L, steps);
    for (int i = 0; i < CE_KINDS; ++i) tot[i] += k[i];
  }
  closeCameras(rig, scene);
  const int n = seedB - seedA + 1;
  std::printf("\n  all: %.1f km in %.0f min, %d takeovers (one every %.2f km); the network drove %.0f%% of the time\n", kmAll, minAll, take,
              take ? kmAll / take : kmAll, 100 * share / n);
  std::printf("RESULT km=%.3f min=%.1f takeovers=%d collision=%d lane=%d off=%d roll=%d stuck=%d hesitated=%d stopped=%d\n", kmAll, minAll, take,
              tot[CE_COLLISION], tot[CE_LANE], tot[CE_OFF_ROAD], tot[CE_ROLLOVER], tot[CE_STUCK], tot[CE_HESITATED], stopped);
  return 0;
}

// --------------------------------------------------------------------------------- judging

namespace {
struct CourseScore {
  double km = 0, min = 0;
  int take = 0, c[CE_KINDS] = {}, stopped = 0;
  bool ok = false;
};
CourseScore parseCourse(const std::string& path) {
  CourseScore s;
  std::ifstream in(path);
  std::string line;
  while (std::getline(in, line))
    if (line.rfind("RESULT ", 0) == 0)
      s.ok = std::sscanf(line.c_str(), "RESULT km=%lf min=%lf takeovers=%d collision=%d lane=%d off=%d roll=%d stuck=%d hesitated=%d stopped=%d", &s.km,
                         &s.min, &s.take, &s.c[0], &s.c[1], &s.c[2], &s.c[3], &s.c[4], &s.c[5], &s.stopped) == 10;
  return s;
}
}  // namespace

// Every checkpoint of a run drives the validation courses (each in its own process, `jobs` at
// a time); the one with the fewest takeovers is copied to best.bin.
int runCourseJudge(const char* self, const std::string& run, int seedA, int seedB, float km, int jobs) {
  std::vector<std::string> ckpts;
  std::error_code ec;
  for (auto& e : fs::directory_iterator(run, ec)) {
    std::string n = e.path().filename().string();
    if (n.rfind("ckpt_", 0) == 0 && e.path().extension() == ".bin") ckpts.push_back(e.path().string());
  }
  std::sort(ckpts.begin(), ckpts.end());
  if (ckpts.empty()) return std::printf("no checkpoints in %s\n", run.c_str()), 1;
  char seeds[32], kmArg[16];
  std::snprintf(seeds, sizeof seeds, "%d-%d", seedA, seedB), std::snprintf(kmArg, sizeof kmArg, "%g", km);
  std::printf("judging %zu checkpoints on courses %s (%g km each, mixed conditions), %d at a time\n", ckpts.size(), seeds, km, jobs);
  std::fflush(stdout);
  // A checkpoint whose run fails (most often: no window, because the Mac slept or the lid was
  // closed) is tried again, up to three times, after a pause.
  constexpr int TRIES = 3;
  std::map<pid_t, size_t> running;
  std::vector<std::string> outs(ckpts.size());
  std::vector<int> tries(ckpts.size(), 0);
  std::deque<size_t> todo;
  for (size_t k = 0; k < ckpts.size(); ++k) todo.push_back(k);
  size_t done = 0;
  while (done < ckpts.size()) {
    while (!todo.empty() && (int)running.size() < jobs) {
      size_t k = todo.front();
      todo.pop_front();
      if (tries[k]++ > 0) std::this_thread::sleep_for(std::chrono::seconds(20));
      outs[k] = (fs::path(run) / ("cjudge_" + fs::path(ckpts[k]).stem().string().substr(5) + ".txt")).string();
      posix_spawn_file_actions_t fa;
      posix_spawn_file_actions_init(&fa);
      posix_spawn_file_actions_addopen(&fa, 1, outs[k].c_str(), O_WRONLY | O_CREAT | O_TRUNC, 0644);
      posix_spawn_file_actions_adddup2(&fa, 1, 2);
      const char* argv[] = {self, "course", "--net", ckpts[k].c_str(), "--seeds", seeds, "--km", kmArg, "--mix", "--log", nullptr};
      pid_t pid;
      if (posix_spawn(&pid, self, &fa, nullptr, (char* const*)argv, environ) != 0) return std::printf("couldn't start %s\n", self), 1;
      posix_spawn_file_actions_destroy(&fa);
      running[pid] = k;
    }
    int status = 0;
    pid_t pid = waitpid(-1, &status, 0);
    if (pid <= 0) break;
    if (running.count(pid)) {
      size_t k = running[pid];
      running.erase(pid);
      CourseScore s = parseCourse(outs[k]);
      if (!s.ok && tries[k] < TRIES) {
        std::printf("  %s: failed, trying again\n", fs::path(ckpts[k]).filename().c_str());
        todo.push_back(k);
      } else {
        ++done;
        std::printf("  %s: %s\n", fs::path(ckpts[k]).filename().c_str(),
                    s.ok ? (std::to_string(s.take) + " takeovers in " + std::to_string(s.km).substr(0, 5) + " km").c_str() : "failed, see cjudge_*.txt");
      }
      std::fflush(stdout);
    }
  }
  // the course driver on the same courses
  CourseScore expert;
  for (int sd = seedA; sd <= seedB; ++sd) {
    CourseConditions c = conditionsOf(sd);
    CourseWorld w;
    w.init({c.kind, (uint64_t)sd, km * 1000}, c.car, c.weather);
    while (!w.finished && w.t < TIME_LIMIT) w.step();
    expert.km += w.odo / 1000, expert.min += w.t / 60, expert.take += w.total(), expert.stopped += !w.refused.empty();
    for (int i = 0; i < CE_KINDS; ++i) expert.c[i] += w.counts[i];
  }
  std::map<int, std::pair<double, double>> loss;
  std::ifstream lf((fs::path(run) / "log.csv").string());
  std::string line;
  std::getline(lf, line);
  while (std::getline(lf, line)) {
    int ep;
    double tr, ho;
    if (std::sscanf(line.c_str(), "%d,%lf,%lf", &ep, &tr, &ho) == 3) loss[ep] = {tr, ho};
  }
  std::printf("\n%-14s %9s %9s %7s %6s %5s %5s %5s %5s %5s %5s %5s %8s\n", "driver", "train", "held-out", "km", "take", "coll", "lane", "off", "roll",
              "stuck", "hes", "stop", "km each");
  int best = -1, failed = 0;
  std::vector<CourseScore> sc;
  for (size_t k = 0; k < ckpts.size(); ++k) {
    sc.push_back(parseCourse(outs[k]));
    const CourseScore& s = sc.back();
    failed += !s.ok;
    if (s.ok && (best < 0 || s.take < sc[best].take || (s.take == sc[best].take && s.km > sc[best].km))) best = int(k);
  }
  for (size_t k = 0; k < ckpts.size(); ++k) {
    const CourseScore& s = sc[k];
    int ep = std::atoi(fs::path(ckpts[k]).stem().string().c_str() + 5);
    auto l = loss.count(ep) ? loss[ep] : std::pair<double, double>{NAN, NAN};
    std::printf("%-14s %9.5f %9.5f %7.2f %6d %5d %5d %5d %5d %5d %5d %5d %8.2f%s\n", ("epoch " + std::to_string(ep)).c_str(), l.first, l.second, s.km,
                s.take, s.c[0], s.c[1], s.c[2], s.c[3], s.c[4], s.c[5], s.stopped, s.take ? s.km / s.take : s.km, int(k) == best ? "  <- best" : "");
  }
  std::printf("%-14s %9s %9s %7.2f %6d %5d %5d %5d %5d %5d %5d %5d %8.2f\n", "course driver", "", "", expert.km, expert.take, expert.c[0], expert.c[1],
              expert.c[2], expert.c[3], expert.c[4], expert.c[5], expert.stopped, expert.take ? expert.km / expert.take : expert.km);
  // The best of some checkpoints is not the best of all: then best.bin is left as it was.
  if (failed) return std::printf("\n%d checkpoint%s never drove; best.bin left as it was. Run the judge again.\n", failed, failed > 1 ? "s" : ""), 1;
  if (best >= 0) {
    fs::copy_file(ckpts[best], fs::path(run) / "best.bin", fs::copy_options::overwrite_existing, ec);
    std::printf("\nbest: %s, copied to %s\n", fs::path(ckpts[best]).filename().c_str(), (fs::path(run) / "best.bin").c_str());
  }
  return best >= 0 ? 0 : 1;
}

// ------------------------------------------------------------------- what the cameras see

// `fsdsim course-cams`: the network's 64x64 input at a few moments of one seed's course, side by
// side and enlarged, to check the cameras before recording.
int runCourseCams(int seed, float km, const char* out, const std::string& kinds, const std::string& car, const Weather* wx,
                  const std::string& times) {
  CameraRig rig;
  CourseScene scene;
  if (!openCameras(rig, "fsdsim course-cams")) return 1;
  CourseConditions c = conditionsOf(seed);
  if (!kinds.empty()) courseKindByName(kinds, c.kind);
  if (!car.empty()) c.car = car;
  if (wx) c.weather = *wx;
  CourseWorld w;
  setUp(w, seed, km, c);
  scene.build(*w.course, w.weather);
  std::vector<double> at;
  for (size_t i = 0; i < times.size();) {
    size_t j = times.find(',', i);
    at.push_back(std::atof(times.substr(i, j == std::string::npos ? std::string::npos : j - i).c_str()));
    i = j == std::string::npos ? times.size() : j + 1;
  }
  if (at.empty())
    for (int k = 0; k < 6; ++k) at.push_back(10 + k * 30);
  const int shots = (int)at.size(), Z = 4;
  Image sheet = GenImageColor(shots * 64 * Z, 64 * Z, BLACK);
  uint8_t img[64 * 64 * 3];
  for (int k = 0; k < shots; ++k) {
    while (w.t < at[k] - 1e-6 && !w.finished) w.step();
    if (k == 0 || at[k] != at[k - 1])
      std::printf("  t=%.1f s=%.0f v=%.1f lat=%+.2f %s\n", w.t, w.s, w.car.v, w.lat, zoneName(w.course->at(w.s).zone).c_str());
    captureCourse(rig, w, scene, img);
    for (int y = 0; y < 64 * Z; ++y)
      for (int x = 0; x < 64 * Z; ++x) {
        const uint8_t* p = img + ((y / Z) * 64 + x / Z) * 3;
        ImageDrawPixel(&sheet, k * 64 * Z + x, y, Color{p[0], p[1], p[2], 255});
      }
  }
  ExportImage(sheet, out);
  UnloadImage(sheet);
  std::printf("%s %d, %s, %s: %d views -> %s\n", courseKindName(c.kind), seed, w.carPreset.c_str(), w.weather.name.c_str(), shots, out);
  closeCameras(rig, scene);
  return 0;
}

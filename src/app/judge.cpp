// Guide step 9: "keep the checkpoint with the fewest interventions, not the lowest loss".
// Each checkpoint drives the validation seeds in its own process (`fsdsim eval --net`),
// several at a time; then the rules drive the same seeds for comparison.
#include <spawn.h>
#include <sys/wait.h>
#include <fcntl.h>
#include <algorithm>
#include <chrono>
#include <cstdio>
#include <cmath>
#include <deque>
#include <filesystem>
#include <fstream>
#include <map>
#include <string>
#include <thread>
#include <vector>
#include "world.hpp"

extern char** environ;
namespace fs = std::filesystem;

namespace {
struct Score {
  double km = 0, min = 0;
  int c[KINDS] = {}, redMet = 0, redStop = 0;
  bool ok = false;
  int total() const {
    int n = 0;
    for (int k : c) n += k;
    return n;
  }
};

Score parse(const std::string& path) {
  Score s;
  std::ifstream in(path);
  std::string line;
  while (std::getline(in, line))
    if (line.rfind("RESULT ", 0) == 0)
      s.ok = std::sscanf(line.c_str(),
                         "RESULT km=%lf min=%lf collision=%d lane=%d red=%d stuck=%d redmet=%d redstop=%d hesitated=%d",
                         &s.km, &s.min, &s.c[0], &s.c[1], &s.c[2], &s.c[3], &s.redMet, &s.redStop,
                         &s.c[HESITATED]) >= 6;
  return s;
}
}  // namespace

int runJudge(const char* self, const std::string& run, int seedA, int seedB, float minutes, int nNpc, int nPed,
             int jobs) {
  std::vector<std::string> ckpts;
  std::error_code ec;
  for (auto& e : fs::directory_iterator(run, ec)) {
    std::string n = e.path().filename().string();
    if (n.rfind("ckpt_", 0) == 0 && e.path().extension() == ".bin") ckpts.push_back(e.path().string());
  }
  std::sort(ckpts.begin(), ckpts.end());
  if (ckpts.empty()) {
    std::printf("no checkpoints in %s (fsdsim train first)\n", run.c_str());
    return 1;
  }
  char seeds[32], mins[16], cars[16], peds[16];
  std::snprintf(seeds, sizeof seeds, "%d-%d", seedA, seedB);
  std::snprintf(mins, sizeof mins, "%g", minutes);
  std::snprintf(cars, sizeof cars, "%d", nNpc);
  std::snprintf(peds, sizeof peds, "%d", nPed);
  std::printf("judging %zu checkpoints by driving seeds %s, %s min each, %d at a time\n", ckpts.size(), seeds, mins,
              jobs);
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
      outs[k] = (fs::path(run) / ("judge_" + fs::path(ckpts[k]).stem().string().substr(5) + ".txt")).string();
      posix_spawn_file_actions_t fa;
      posix_spawn_file_actions_init(&fa);
      posix_spawn_file_actions_addopen(&fa, 1, outs[k].c_str(), O_WRONLY | O_CREAT | O_TRUNC, 0644);
      posix_spawn_file_actions_adddup2(&fa, 1, 2);
      std::vector<const char*> argv = {self, "eval", "--net", ckpts[k].c_str(), "--seeds", seeds, "--minutes", mins,
                                       "--cars", cars, "--peds", peds};
      if (World::mixConditions) argv.push_back("--mix");
      argv.push_back(nullptr);
      pid_t pid;
      if (posix_spawn(&pid, self, &fa, nullptr, (char* const*)argv.data(), environ) != 0) {
        std::printf("couldn't start %s\n", self);
        return 1;
      }
      posix_spawn_file_actions_destroy(&fa);
      running[pid] = k;
    }
    int status = 0;
    pid_t pid = waitpid(-1, &status, 0);
    if (pid <= 0) break;
    if (running.count(pid)) {
      size_t k = running[pid];
      running.erase(pid);
      Score s = parse(outs[k]);
      if (!s.ok && tries[k] < TRIES) {
        std::printf("  %s: failed, trying again\n", fs::path(ckpts[k]).filename().c_str());
        todo.push_back(k);
      } else {
        ++done;
        std::printf("  %s: %s\n", fs::path(ckpts[k]).filename().c_str(),
                    s.ok ? (std::to_string(s.total()) + " interventions in " + std::to_string(s.km).substr(0, 5) + " km").c_str()
                         : "failed, see the judge_*.txt file");
      }
      std::fflush(stdout);
    }
  }

  // Losses from training, to set beside the driving.
  std::map<int, std::pair<double, double>> loss;
  std::ifstream lf((fs::path(run) / "log.csv").string());
  std::string line;
  std::getline(lf, line);
  while (std::getline(lf, line)) {
    int ep;
    double tr, ho;
    if (std::sscanf(line.c_str(), "%d,%lf,%lf", &ep, &tr, &ho) == 3) loss[ep] = {tr, ho};
  }

  // The rules on the same streets.
  Score rules;
  for (int sd = seedA; sd <= seedB; ++sd) {
    World w;
    w.init(sd, nNpc, nPed, true, 6);
    for (int i = 0; i < int(minutes * 60 / World::DT); ++i) w.step();
    rules.km += w.ego.odo / 1000, rules.min += minutes;
    for (int k = 0; k < KINDS; ++k) rules.c[k] += w.tracker.counts[k];
  }

  std::printf("\n%-10s %9s %9s %7s %10s %6s %5s %10s %6s %6s %9s %10s\n", "driver", "train", "held-out", "km",
              "collision", "lane", "red", "hesitated", "stuck", "total", "km each", "reds held");
  int best = -1, failed = 0;
  std::vector<Score> scores;
  for (size_t k = 0; k < ckpts.size(); ++k) {
    Score s = parse(outs[k]);
    scores.push_back(s);
    failed += !s.ok;
    if (s.ok && (best < 0 || s.total() < scores[best].total() ||
                 (s.total() == scores[best].total() && s.km > scores[best].km)))
      best = int(k);
  }
  for (size_t k = 0; k < ckpts.size(); ++k) {
    const Score& s = scores[k];
    int ep = std::atoi(fs::path(ckpts[k]).stem().string().c_str() + 5);
    auto l = loss.count(ep) ? loss[ep] : std::pair<double, double>{NAN, NAN};
    char reds[24];
    std::snprintf(reds, sizeof reds, "%d/%d", s.redStop, s.redMet);
    std::printf("%-10s %9.5f %9.5f %7.2f %10d %6d %5d %10d %6d %6d %9.2f %10s%s\n", ("epoch " + std::to_string(ep)).c_str(),
                l.first, l.second, s.km, s.c[0], s.c[1], s.c[2], s.c[HESITATED], s.c[3], s.total(),
                s.total() ? s.km / s.total() : s.km, reds, int(k) == best ? "  <- best" : "");
  }
  std::printf("%-10s %9s %9s %7.2f %10d %6d %5d %10d %6d %6d %9.2f\n", "rules v6", "", "", rules.km, rules.c[0],
              rules.c[1], rules.c[2], rules.c[HESITATED], rules.c[3], rules.total(),
              rules.total() ? rules.km / rules.total() : rules.km);
  // The best of some checkpoints is not the best of all: then best.bin is left as it was.
  if (failed) return std::printf("\n%d checkpoint%s never drove; best.bin left as it was. Run the judge again.\n", failed, failed > 1 ? "s" : ""), 1;
  if (best >= 0) {
    fs::copy_file(ckpts[best], fs::path(run) / "best.bin", fs::copy_options::overwrite_existing, ec);
    std::printf("\nbest: %s, copied to %s\n", fs::path(ckpts[best]).filename().c_str(),
                (fs::path(run) / "best.bin").c_str());
  }
  return best >= 0 ? 0 : 1;
}

// Step 9: score a checkpoint the only way that counts, by letting it drive. Same scoreboard
// as the rules: after an intervention the "human" (rules v6) drives for 15 s.
#include <algorithm>
#include <chrono>
#include <cstdio>
#include "netdrive.hpp"

int runNetEval(const char* ckpt, int seedA, int seedB, float minutes, int nNpc, int nPed, bool log) {
  if (seedB >= 2000 && seedA < 2000) {
    std::puts("Don't mix final-race seeds (2000+) with others.");
    return 1;
  }
  CameraRig rig;
  rig.open("fsdsim eval");
  NetDriver drv;
  if (!drv.load(ckpt)) {
    std::printf("can't load checkpoint %s\n", ckpt);
    rig.close();
    return 1;
  }
  std::printf("network %s on seeds %d-%d, %.1f min each, %d cars, %d pedestrians\n", ckpt, seedA, seedB, minutes,
              nNpc, nPed);
  std::printf("%6s %7s %6s %10s %6s %5s %10s %6s %6s %8s\n", "seed", "km", "min", "collision", "lane", "red",
              "hesitated", "stuck", "total", "sec");
  int tot[KINDS] = {}, redMet = 0, redRun = 0;
  double km = 0, mins = 0, netShare = 0;
  long decisions = 0, pastSteps = 0;
  for (int sd = seedA; sd <= seedB; ++sd) {
    auto t0 = std::chrono::steady_clock::now();
    World w;
    w.init(sd, nNpc, nPed, true, 6);
    w.ego.external = true;
    int steps = int(minutes * 60 / World::DT), netSteps = 0;
    // Red lights met: an approach where the network saw red within 25 m of the line and was still
    // driving when the car crossed it: either on red (ran it) or after green (stopped for it).
    int approach = -1;
    bool sawRed = false;
    for (int i = 0; i < steps; ++i) {
      if (!w.tracker.expertDriving(w.t)) {  // while the "human" drives, the network rests
        w.ego.externalCmd = drv.decide(w, rig);
        ++netSteps;
        pastSteps += drv.hadPast();
      } else {
        drv.watch(w, rig);  // a two-frame net looks again just before it takes back the wheel
      }
      int redBefore = w.tracker.counts[RED_LIGHT];
      bool netDrove = !w.tracker.expertDriving(w.t);
      size_t logged = w.tracker.log.size();
      w.step();
      if (log && w.tracker.log.size() > logged) {  // --log: where each takeover happened
        const Route& R = w.ego.route;
        const Lane& at = w.city.lanes[R.lanes[R.indexAt(w.ego.s + spec::FRONT_OFFSET)]];
        static const char* turns[] = {"left", "straight", "right"};
        const Intervention& iv = w.tracker.log.back();
        std::printf("TAKEOVER seed=%d t=%.1f kind=%s on=%s v=%.1f %s\n", sd, w.t, kindName(iv.kind),
                    at.connector ? TextFormat("junction-%s", turns[at.turn]) : "street", w.ego.car.v, iv.what);
      }
      const Route& R = w.ego.route;
      double front = w.ego.s + spec::FRONT_OFFSET;
      int k = R.indexAt(front);
      const Lane& L = w.city.lanes[R.lanes[k]];
      if (!L.connector && L.signal >= 0) {
        if (R.lanes[k] != approach) approach = R.lanes[k], sawRed = false;
        if (netDrove && R.start[k] + L.length - front < 25 && w.city.lightAt(approach, w.t) == Light::Red)
          sawRed = true;
      } else if (L.connector && approach >= 0 && L.from == approach) {
        bool ran = w.tracker.counts[RED_LIGHT] > redBefore;
        if (netDrove && (sawRed || ran)) ++redMet, redRun += ran;
        approach = -1;
      }
    }
    const int* c = w.tracker.counts;
    double sec = std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count();
    std::printf("%6d %7.2f %6.1f %10d %6d %5d %10d %6d %6d %8.1f%s\n", sd, w.ego.odo / 1000, minutes, c[0], c[1], c[2],
                c[HESITATED], c[3], w.tracker.total(), sec, conditionsNote(w).c_str());
    std::fflush(stdout);
    for (int k = 0; k < KINDS; ++k) tot[k] += c[k];
    km += w.ego.odo / 1000;
    mins += minutes;
    netShare += double(netSteps) / steps;
    decisions += netSteps;
  }
  rig.close();
  int all = 0;
  for (int k = 0; k < KINDS; ++k) all += tot[k];
  std::printf("%6s %7.2f %6.1f %10d %6d %5d %10d %6d %6d\n\n", "all", km, mins, tot[0], tot[1], tot[2], tot[HESITATED],
              tot[3], all);
  if (all) std::printf("one intervention every %.2f km, every %.1f min\n", km / all, mins / all);
  std::printf("the network drove %.0f%% of the time; the rules took over for the rest\n",
              100 * netShare / (seedB - seedA + 1));
  if (drv.twoFrame())
    std::printf("two frames: the frame from 0.3 s before was there for %.2f%% of decisions\n",
                decisions ? 100.0 * pastSteps / decisions : 0.0);
  std::printf("red lights met while the network drove: %d, stopped for %d (%.0f%%), ran %d\n", redMet, redMet - redRun,
              redMet ? 100.0 * (redMet - redRun) / redMet : 0.0, redRun);
  // One line for `fsdsim judge` to read.
  std::printf("RESULT km=%.3f min=%.1f collision=%d lane=%d red=%d stuck=%d redmet=%d redstop=%d hesitated=%d\n", km,
              mins, tot[0], tot[1], tot[2], tot[3], redMet, redMet - redRun, tot[HESITATED]);
  return 0;
}

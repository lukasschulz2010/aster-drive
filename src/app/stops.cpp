// Step 11: where does it stop, and why? Each time the car comes to a stop (from 1 m/s or
// more to under 0.1) while the network has the wheel, wait 1 s and look at what's ahead:
// its stop line, the car in front, a pedestrian, or nothing. With no checkpoint the rules
// (v6) drive instead, for comparison.
#include <algorithm>
#include <cstdio>
#include <vector>
#include "netdrive.hpp"

namespace {
enum Why { AT_LINE, SHORT_OF_LINE, BEHIND_CAR, FOR_PED, IN_JUNCTION, FOR_NOTHING, WHYS };
const char* whyName[] = {"at the stop line (< 3 m)", "short of the stop line", "behind a car", "for a pedestrian",
                         "in the junction", "for nothing ahead"};

// What rules v6 would ask the pedal for now, leaving the oracle's own memory as it was.
float wouldGo(World& w) {
  JunctionMemory m = w.ego.oracleMem;
  float st = w.ego.oracleStill;
  float a = w.expertCmd().accel;
  w.ego.oracleMem = m, w.ego.oracleStill = st;
  return a;
}

float median(std::vector<float> v) {
  if (v.empty()) return 0;
  std::sort(v.begin(), v.end());
  return v[v.size() / 2];
}
}  // namespace

int runStops(const char* ckpt, int seedA, int seedB, float minutes, int nNpc, int nPed) {
  CameraRig rig;
  rig.open("fsdsim stops");
  NetDriver drv;
  if (ckpt && !drv.load(ckpt)) {
    std::printf("can't load checkpoint %s\n", ckpt);
    rig.close();
    return 1;
  }
  std::printf("%s on seeds %d-%d, %.1f min each: every stop, 1 s after the car halts\n\n", ckpt ? ckpt : "rules v6",
              seedA, seedB, minutes);
  int n[WHYS] = {}, go[WHYS] = {}, shortRed = 0, shortGreen = 0;
  std::vector<float> dist[WHYS];
  double km = 0;
  for (int sd = seedA; sd <= seedB; ++sd) {
    World w;
    w.init(sd, nNpc, nPed, true, 6);
    w.ego.external = ckpt != nullptr;
    bool moving = false;
    double haltedAt = -1;
    const int steps = int(minutes * 60 / World::DT);
    for (int i = 0; i < steps; ++i) {
      bool netHas = ckpt && !w.tracker.expertDriving(w.t);
      if (netHas) w.ego.externalCmd = drv.decide(w, rig);
      else if (ckpt) drv.watch(w, rig);
      w.step();
      if (ckpt && w.tracker.expertDriving(w.t)) {  // only the network's own stops count
        moving = false, haltedAt = -1;
        continue;
      }
      float v = w.ego.car.v;
      if (v >= 1.f) moving = true, haltedAt = -1;
      if (moving && v < 0.1f) moving = false, haltedAt = w.t;
      if (haltedAt < 0 || w.t < haltedAt + 1.0) continue;
      haltedAt = -1;
      if (v >= 0.1f) continue;  // it crept on within the second
      AheadView a = w.ahead();
      const Route& R = w.ego.route;
      bool inJunction = w.city.lanes[R.lanes[R.indexAt(w.ego.s + spec::FRONT_OFFSET)]].connector;
      int why;
      float d = 0;
      if (a.line > -2 && a.line < a.lead && !inJunction)
        why = a.line < 3 ? AT_LINE : SHORT_OF_LINE, d = a.line;
      else if (a.lead < 12)
        why = BEHIND_CAR, d = a.lead;
      else if (a.ped < 15)
        why = FOR_PED, d = a.ped;
      else
        why = inJunction ? IN_JUNCTION : FOR_NOTHING;
      ++n[why];
      dist[why].push_back(d);
      go[why] += wouldGo(w) >= HESITATE_ACCEL;
      if (why == SHORT_OF_LINE) (a.light == Light::Red ? shortRed : shortGreen) += 1;
    }
    km += w.ego.odo / 1000;
  }
  rig.close();
  int all = 0;
  for (int k = 0; k < WHYS; ++k) all += n[k];
  std::printf("%-27s %6s %7s %10s %22s\n", "stopped", "stops", "share", "median m", "rules would pull away");
  for (int k = 0; k < WHYS; ++k)
    std::printf("%-27s %6d %6.0f%% %10s %21.0f%%\n", whyName[k], n[k], all ? 100.0 * n[k] / all : 0.0,
                k == AT_LINE || k == SHORT_OF_LINE ? TextFormat("%.1f", median(dist[k]))
                : k == BEHIND_CAR                ? TextFormat("%.1f", median(dist[k]))
                                                 : "",
                n[k] ? 100.0 * go[k] / n[k] : 0.0);
  std::printf("%-27s %6d   in %.1f km\n", "all", all, km);
  std::printf("short of the line: %d at red or yellow, %d at green (median distance is front bumper to the line;\n"
              "behind a car, front bumper to its rear)\n",
              shortRed, shortGreen);
  int bad = 0;
  for (int k = 0; k < WHYS; ++k) bad += go[k];
  std::printf("RESULT stops=%d short=%d nothing=%d wouldgo=%d km=%.2f\n", all, n[SHORT_OF_LINE],
              n[FOR_NOTHING] + n[IN_JUNCTION], bad, km);
  return 0;
}

// Headless modes: eval (step 6 scoreboard), traffic-test (step 3 check), selftest (steps 2 and 4),
// telemetry (a recorded run stepped again, the car's telemetry written out).
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <filesystem>
#include <set>
#include <string>
#include <utility>
#include <vector>
#include "dataset.hpp"
#include "engine_sound.hpp"
#include "net.hpp"
#include "replay.hpp"
#include "world.hpp"

int runEval(int rules, int seedA, int seedB, float minutes, int nNpc, int nPed) {
  std::printf("rules v%d | seeds %d-%d | %.1f simulated min each | %d cars, %d pedestrians\n\n", rules, seedA,
              seedB, minutes, nNpc, nPed);
  std::printf("%6s %7s %6s %10s %6s %5s %6s %6s\n", "seed", "km", "min", "collision", "lane", "red", "stuck",
              "total");
  int tot[4] = {0, 0, 0, 0};
  double km = 0, mins = 0;
  for (int sd = seedA; sd <= seedB; ++sd) {
    World w;
    w.init(sd, nNpc, nPed, true, rules);
    int steps = int(minutes * 60 / World::DT);
    for (int i = 0; i < steps; ++i) w.step();
    const int* c = w.tracker.counts;
    std::printf("%6d %7.2f %6.1f %10d %6d %5d %6d %6d\n", sd, w.ego.odo / 1000, minutes, c[0], c[1], c[2], c[3],
                w.tracker.total());
    for (int k = 0; k < 4; ++k) tot[k] += c[k];
    km += w.ego.odo / 1000;
    mins += minutes;
  }
  int all = tot[0] + tot[1] + tot[2] + tot[3];
  std::printf("%6s %7.2f %6.1f %10d %6d %5d %6d %6d\n\n", "all", km, mins, tot[0], tot[1], tot[2], tot[3], all);
  if (all)
    std::printf("one intervention every %.2f km, every %.1f min\n", km / all, mins / all);
  else
    std::printf("no interventions in %.2f km\n", km);
  return 0;
}

int runTrafficTest(int seed, float minutes, int nNpc, int nPed) {
  World w;
  w.init(seed, nNpc, nPed, false, 6);
  std::set<std::pair<int, int>> touching, pedTouching;
  int crashes = 0, pedHits = 0;
  int steps = int(minutes * 60 / World::DT);
  double moved = 0;
  for (int s = 0; s < steps; ++s) {
    w.step();
    std::vector<Sample> pose(w.npcs.size());
    for (int i = 0; i < (int)w.npcs.size(); ++i) {
      if (!w.npcs[i].live) continue;
      pose[i] = w.npcPose(i);
      moved += w.npcs[i].v * World::DT;
    }
    std::set<std::pair<int, int>> now, pedNow;
    for (int i = 0; i < (int)w.npcs.size(); ++i) {
      if (!w.npcs[i].live) continue;
      for (int j = i + 1; j < (int)w.npcs.size(); ++j)
        if (w.npcs[j].live && dist2(pose[i].p, pose[j].p) < 36.f &&
            obbOverlap(pose[i].p, pose[i].heading, pose[j].p, pose[j].heading, spec::HALF_L, spec::HALF_W)) {
          now.insert({i, j});
          if (!touching.count({i, j})) ++crashes;
        }
      Vec2 f = dirOf(pose[i].heading), r = rightOf(f);
      for (int k = 0; k < (int)w.peds.size(); ++k) {
        Vec2 d = w.peds[k].pos - pose[i].p;
        if (std::abs(dot(d, f)) < spec::HALF_L + 0.3f && std::abs(dot(d, r)) < spec::HALF_W + 0.3f) {
          pedNow.insert({i, k});
          if (!pedTouching.count({i, k})) ++pedHits;
        }
      }
    }
    touching = now;
    pedTouching = pedNow;
  }
  std::printf("traffic only | seed %d | %.1f simulated min | %d cars, %d pedestrians\n", seed, minutes, nNpc, nPed);
  std::printf("  distance driven by traffic   %.1f km\n", moved / 1000);
  std::printf("  car-car collisions           %d\n", crashes);
  std::printf("  cars hitting pedestrians     %d\n", pedHits);
  std::printf("  red lights run               %d\n", w.npcRedRuns);
  std::printf("  gridlocked cars lifted out   %d\n", w.npcRespawns);
  bool ok = crashes == 0 && w.npcRedRuns == 0;
  std::printf("%s: traffic %s\n", ok ? "PASS" : "FAIL", ok ? "never makes a mistake" : "made mistakes");
  return ok ? 0 : 1;
}

// Drive one right turn with pure pursuit at a fixed speed; return the worst lateral error.
static float turnTest(const City& city, float speed) {
  int conn = -1;
  for (int id : city.connectors)
    if (city.lanes[id].turn == RIGHT && city.nodes[city.lanes[id].node].degree == 4) {
      conn = id;
      break;
    }
  const Lane& C = city.lanes[conn];
  Route R;
  R.reset(&city, C.from);
  R.push(conn);
  R.push(C.to);
  double s = 20;
  Sample q = R.at(s);
  Car car{q.p.x, q.p.y, q.heading, speed, 0};
  float worst = 0;
  for (int i = 0; i < 4000 && s < R.start[2] + 25; ++i) {
    Sample tgt = R.at(s + 6);
    float alpha = std::atan2(tgt.p.y - car.y, tgt.p.x - car.x) - car.yaw;
    float Ld = std::max(1.f, dist(tgt.p, carPos(car)));
    Cmd cmd{std::atan(2 * spec::L * std::sin(alpha) / Ld), 2.f * (speed - car.v)};
    for (int k = 0; k < 5; ++k) stepCar(car, cmd, 0.01f);
    float latRear, lat;
    s = R.project(carPos(car), s, latRear);
    R.project(carCentre(car), s + spec::CENTER_OFFSET, lat);
    worst = std::max(worst, std::abs(lat));
  }
  return worst;
}

int runSelftest() {
  City city;
  city.build(1);
  int fails = 0;
  auto check = [&](bool ok, const char* what) {
    std::printf("%s  %s\n", ok ? "PASS" : "FAIL", what);
    fails += !ok;
  };

  int sig = 0;
  for (auto& n : city.nodes) sig += n.signal >= 0;
  check(sig == 12, "the 4x4 grid has 12 signalised junctions, like the video's city");

  bool linked = true;
  for (int id : city.streetLanes) linked &= !city.lanes[id].next.empty();
  for (int id : city.connectors) linked &= city.lanes[id].to >= 0;
  check(linked, "every lane end leads somewhere");

  bool safe = true;
  for (auto& s : city.signals)
    for (double t = 0; t < Signal::CYCLE; t += 0.05) safe &= s.at(t, 0) == Light::Red || s.at(t, 1) == Light::Red;
  check(safe, "no junction is ever open both ways");

  bool lefts = true;
  for (int id : city.connectors) {
    const Lane& L = city.lanes[id];
    if (L.turn != LEFT || city.nodes[L.node].degree != 4) continue;
    int opp = city.nodes[L.node].inLane[(L.inDir + 2) % 4];
    bool found = false;
    for (int c : city.lanes[opp].next)
      if (city.lanes[c].turn == STRAIGHT)
        found = std::find(L.conflicts.begin(), L.conflicts.end(), c) != L.conflicts.end();
    lefts &= found;
  }
  check(lefts, "unprotected lefts conflict with oncoming straight traffic");

  std::vector<int> seen(city.walkV.size(), 0), stack{0};
  seen[0] = 1;
  while (!stack.empty()) {
    int v = stack.back();
    stack.pop_back();
    for (int e : city.walkV[v].edges) {
      int o = city.walkE[e].a == v ? city.walkE[e].b : city.walkE[e].a;
      if (!seen[o]) seen[o] = 1, stack.push_back(o);
    }
  }
  bool walkable = true;
  for (int s : seen) walkable &= s == 1;
  check(walkable, "pedestrians can reach every corner of the city");

  float fast = turnTest(city, 13.4f), slow = turnTest(city, 4.47f);
  std::printf("      right turn (4.25 m radius) at 30 mph: worst lateral error %.2f m\n", fast);
  std::printf("      right turn (4.25 m radius) at 10 mph: worst lateral error %.2f m\n", slow);
  check(fast > 1.75f, "a right turn at 30 mph sails wide: the tyres can't hold it");
  check(slow < 1.75f, "the same turn at 10 mph stays in its lane");

  // Step 11. Asking the rules what they'd do must leave the world alone: two runs, one asking
  // three extra times a step (its own memory put back after), must stay identical.
  {
    World a, b;
    a.init(1000, 30, 40, true, 6), b.init(1000, 30, 40, true, 6);
    a.ego.external = b.ego.external = true;
    for (int i = 0; i < int(180 / World::DT); ++i) {
      JunctionMemory m = a.ego.oracleMem;
      float st = a.ego.oracleStill;
      for (int k = 0; k < 3; ++k) a.expertCmd();
      a.ego.oracleMem = m, a.ego.oracleStill = st;
      a.ego.externalCmd = a.rulesCmd(2), b.ego.externalCmd = b.rulesCmd(2);  // a driver that ignores lights
      a.step(), b.step();
    }
    bool same = a.ego.car.x == b.ego.car.x && a.ego.car.y == b.ego.car.y && a.reservation == b.reservation &&
                a.tracker.total() == b.tracker.total() && a.ego.odo == b.ego.odo;
    for (size_t i = 0; i < a.npcs.size(); ++i) same &= a.npcs[i].s == b.npcs[i].s;
    std::printf("      rules v2 at the wheel for 3 min: %d interventions, %d of them hesitating\n", a.tracker.total(),
                a.tracker.counts[HESITATED]);
    check(same, "asking the rules what they would do changes nothing in the world");
  }
  // A network that copied rules v6 perfectly must never be flagged for hesitating.
  {
    int hes = 0, all = 0;
    double km = 0;
    for (int sd = 1000; sd <= 1001; ++sd) {
      World w;
      w.init(sd, 30, 40, true, 6);
      w.ego.external = true;
      for (int i = 0; i < int(600 / World::DT); ++i) {
        w.ego.externalCmd = w.expertCmd();
        w.step();
      }
      hes += w.tracker.counts[HESITATED], all += w.tracker.total(), km += w.ego.odo / 1000;
    }
    std::printf("      perfect copy of rules v6, 2 x 10 min: %.1f km, %d interventions, %d hesitating\n", km, all, hes);
    check(hes == 0, "a perfect copy of the rules never hesitates");
  }
  // Two-frame checkpoints carry their shape; one-frame ones keep the step 8 format.
  {
    auto dir = std::filesystem::temp_directory_path();
    std::string p1 = (dir / "fsdsim_selftest_1.bin").string(), p2 = (dir / "fsdsim_selftest_2.bin").string();
    Net<float> one, two(2), back;
    one.init(3), two.init(4);
    bool ok = one.save(p1) && two.save(p2);
    back.resize(2);
    ok = ok && back.load(p2) && back.frames == 2 && back.gap == 3 && back.params == two.params &&
         back.img.size() == size_t(2) * 64 * 64 * 6;
    ok = ok && back.load(p1) && back.frames == 1 && back.params == one.params && back.img.size() == size_t(2) * 64 * 64 * 3;
    // The earlier frame goes in channels 3-5, and a missing one stands in as the frame itself.
    Record now{}, before{};
    for (int k = 0; k < Net<float>::FRAME; ++k) now.img[k] = uint8_t(k * 7), before.img[k] = uint8_t(255 - k % 251);
    two.resize(2);
    two.setSample(0, now, before.img);
    two.setSample(1, now);
    for (int px = 0; px < 64 * 64 && ok; px += 97)
      for (int c = 0; c < 3; ++c) {
        float n = now.img[px * 3 + c] / 127.5f - 1, b = before.img[px * 3 + c] / 127.5f - 1;
        ok &= two.img[px * 6 + c] == n && two.img[px * 6 + 3 + c] == b;
        ok &= two.img[64 * 64 * 6 + px * 6 + 3 + c] == n;
      }
    std::filesystem::remove(p1), std::filesystem::remove(p2);
    std::printf("      two-frame net: %zu weights, %zu for one frame\n", two.size(), one.size());
    check(ok, "a two-frame checkpoint loads back as one, with the earlier frame in channels 3-5");
  }
  // train --left finds left turns from the labels; check it against where the car really was.
  {
    std::vector<Record> recs;
    std::vector<uint8_t> on, near;  // front bumper on a left-turn connector / approaching or just past one
    const int every = std::max(1, (int)std::lround(1.0 / (RECORD_HZ * World::DT)));
    for (int sd = 1000; sd <= 1001; ++sd) {
      World w;
      w.init(sd, 30, 40, true, 6);
      double leftAt = -1e9;
      for (int i = 0; i < int(600 / World::DT); ++i) {
        bool tick = i % every == 0;
        Record r{};
        if (tick) {
          const Route& R = w.ego.route;
          double front = w.ego.s + spec::FRONT_OFFSET;
          int k = R.indexAt(front), c = k;
          while (c < (int)R.lanes.size() && !w.city.lanes[R.lanes[c]].connector) ++c;
          bool onLeft = w.city.lanes[R.lanes[k]].connector && w.city.lanes[R.lanes[k]].turn == LEFT;
          bool ahead = c < (int)R.lanes.size() && w.city.lanes[R.lanes[c]].turn == LEFT && R.start[c] - front < 25;
          if (onLeft) leftAt = w.t;
          r.speed = w.ego.car.v, r.turn = (uint8_t)w.nextTurn(), r.drive = (uint16_t)sd;
          on.push_back(onLeft), near.push_back(onLeft || ahead || w.t - leftAt < 2.5);
        }
        w.step();
        if (tick) r.steer = w.ego.cmd.steer, recs.push_back(r);
      }
    }
    std::vector<uint8_t> left = leftTurnFrames(recs);
    size_t onN = 0, onHit = 0, marked = 0, wrong = 0;
    for (size_t i = 0; i < recs.size(); ++i) {
      onN += on[i], onHit += on[i] && left[i], marked += left[i], wrong += left[i] && !near[i];
    }
    float found = onN ? float(onHit) / onN : 0, stray = marked ? float(wrong) / marked : 1;
    std::printf("      rules v6, 2 x 10 min: %zu frames on a left turn, %.1f%% found; %zu marked, %.1f%% of them elsewhere\n",
                onN, 100 * found, marked, 100 * stray);
    check(onN > 0 && found > 0.95f && stray < 0.05f, "the labels find 95% of left-turn frames, with under 5% strays");
  }

  // ---- the dynamic car in the city (src/core/dyncar.*): the same Cmd in, the same Car out
  const char* cars[] = {"hatchback", "sedan", "electric", "offroader"};
  Weather dry, ice;
  weatherByName("ice", ice);
  {
    DynCarBox box;
    box.create("electric", 1);
    Car c{10, 5, 0.7f, 0, 0};
    box.place(c);
    for (int i = 0; i < 40; ++i) box.step(c, Cmd{0, 0}, World::DT, dry);
    float off = std::hypot(c.x - 10, c.y - 5);
    std::printf("      parked for 2 s: moved %.1f mm, turned %.4f rad\n", off * 1000, c.yaw - 0.7f);
    check(off < 0.01f && std::abs(c.yaw - 0.7f) < 1e-3f, "a dynamic car placed at a pose reports that pose (rear axle, heading) and stays put");
  }
  bool pullsAway = true, brakes = true, holds = true, turns = true, stopsOnIce = true;
  for (const char* name : cars) {
    DynCarBox box;
    box.create(name, 1);
    Car c{0, 0, 0, 0, 0};
    box.place(c);
    // Asked for 1.5 m/s2 (what the following model asks pulling away) for 5 s.
    float v1 = 0;
    for (int i = 0; i < 100; ++i) {
      box.step(c, Cmd{0, 1.5f}, World::DT, dry);
      if (i == 19) v1 = c.v;
    }
    float got = (c.v - v1) / 4;
    // Asked for -2 m/s2 from there to a stop, then to stay stopped for 3 s.
    float x0 = c.x, vBrake = c.v;
    int n = 0;
    while (c.v > 0.02f && n < 400) box.step(c, Cmd{0, -2.f}, World::DT, dry), ++n;
    float dist = c.x - x0, ideal = vBrake * vBrake / 4, xStop = c.x;
    for (int i = 0; i < 60; ++i) box.step(c, Cmd{0, -0.2f}, World::DT, dry);
    float crept = std::abs(c.x - xStop);
    // A steady 0.1 rad at the wheels, 5 m/s: yaw rate = v tan(delta) / wheelbase (within 6%, for slip).
    for (int i = 0; i < 100; ++i) box.step(c, Cmd{0, 0.8f * (5 - c.v)}, World::DT, dry);
    float yaw0 = 0, t0 = 0, yawRate = 0;
    for (int i = 0; i < 100; ++i) {
      box.step(c, Cmd{0.1f, 0.8f * (5 - c.v)}, World::DT, dry);
      if (i == 59) yaw0 = c.yaw, t0 = i * World::DT;
      if (i == 99) yawRate = wrapAngle(c.yaw - yaw0) / (i * World::DT - t0);
    }
    float wb = name == std::string("hatchback") ? 2.62f : name == std::string("sedan") ? 2.85f : name == std::string("electric") ? 2.875f : 2.79f;
    float kin = 5 * std::tan(0.1f) / wb;
    // On ice from 5 m/s, asked for more than there is: it should still stop near the limit.
    DynCarBox onIce;
    onIce.create(name, 1);
    Car k{0, 0, 0, 5, 0};
    onIce.place(k);
    int m = 0;
    while (k.v > 0.02f && m < 2000) onIce.step(k, Cmd{0, -2.f}, World::DT, ice), ++m;
    float mu = roadFriction(ice) * std::min(1.f, onIce.tyreGrip()), iceIdeal = 25 / (2 * mu * 9.81f);
    std::printf("      %-9s asked +1.5: %.2f m/s2 | asked -2: stopped in %.1f m (%.1f) | held within %.0f mm | yaw rate %.3f (%.3f) | ice: %.1f m (limit %.1f)\n",
                name, got, dist, ideal, crept * 1000, yawRate, kin, k.x, iceIdeal);
    pullsAway = pullsAway && std::abs(got / 1.5f - 1) < 0.12f;  // the manual loses half a second to a shift
    brakes = brakes && dist > 0.97f * ideal && dist < 1.15f * ideal;  // the pedals take 0.2 s to get there
    holds = holds && crept < 0.03f;
    turns = turns && std::abs(yawRate / kin - 1) < 0.06f;
    stopsOnIce = stopsOnIce && k.x < 1.45f * iceIdeal;
  }
  check(pullsAway, "asked for 1.5 m/s2, every dynamic car gives it within 12%");
  check(brakes, "asked for -2 m/s2, each stops within -3% / +15% of v^2 / 4");
  check(holds, "stopped, each stays put (the automatics' creep is held on the brake)");
  check(turns, "0.1 rad of steer at 5 m/s turns each at v tan(delta) / wheelbase, within 6%");
  check(stopsOnIce, "on ice each still stops within 1.45x of v^2 / (2 mu g): ABS, and no engine or motor dragging a locked axle");
  {
    World a;
    a.carPreset = "sedan";
    a.init(1000, 30, 40, true, 6);
    Caution d;
    bool same = a.caution.a == d.a && a.caution.b == d.b && a.caution.bCorner == d.bCorner && a.caution.aLat == d.aLat &&
                a.caution.yellow == d.yellow && a.caution.vScale == d.vScale && a.caution.gapT == d.gapT;
    check(same, "on a dry road the dynamic car is driven by the same rules as the kinematic one");
    for (int i = 0; i < 400; ++i) a.step();
    World b = a;  // a copy carries its own car
    for (int i = 0; i < 400; ++i) a.step(), b.step();
    check(a.ego.car.x == b.ego.car.x && a.ego.car.y == b.ego.car.y && a.ego.car.v == b.ego.car.v && a.ego.car.v > 0.f,
          "a copied world carries on identically: the dynamic car is copied with it");
    World c;
    c.carPreset = "sedan";
    c.weather = ice;
    c.init(1000, 30, 40, true, 6);
    std::printf("      on ice: pull away %.2f, brake %.2f, bends %.2f m/s2, %.0f%% of the limit, %.1f s gaps\n", c.caution.a, c.caution.b,
                c.caution.aLat, 100 * c.caution.vScale, c.caution.gapT);
    check(c.caution.b < 0.5f && c.caution.aLat < 0.3f && c.caution.vScale < 0.3f, "on ice the rules driver and the traffic plan for a tenth of the grip");
  }
  // ---- engine sound: its pitch is the firing frequency, and it gets louder under load
  {
    const int rate = 44100;
    // Two seconds of sound; power at one frequency by Goertzel's recurrence.
    auto listen = [&](EngineSound& e, float& rms) {
      std::vector<float> x(2 * rate);
      e.render(x.data(), rate, rate);  // let it settle
      e.render(x.data(), 2 * rate, rate);
      double power = 0;
      for (float s : x) power += s * s;
      rms = (float)std::sqrt(power / x.size());
      return x;
    };
    auto powerAt = [&](const std::vector<float>& x, double hz) {
      double c = 2 * std::cos(2 * 3.14159265358979 * hz / rate), a = 0, b = 0;
      for (float s : x) {
        double n = s + c * a - b;
        b = a, a = n;
      }
      return a * a + b * b - c * a * b;
    };
    bool ok = true;
    float rmsIdle = 0, rmsPull = 0, rms = 0;
    for (auto [cyl, rpm] : {std::pair{4, 3000.f}, {4, 6000.f}, {6, 2400.f}}) {
      EngineSound e;
      e.cylinders = cyl, e.rpm = rpm, e.load = 0.8f;
      std::vector<float> x = listen(e, rms);
      // Every harmonic of the engine cycle (rpm / 120) up to 2 kHz: which is loudest?
      double cycle = rpm / 120, top = 0, loudest = 0;
      for (int k = 1; k * cycle < 2000; ++k)
        if (double p = powerAt(x, k * cycle); p > top) top = p, loudest = k * cycle;
      float want = rpm / 60 * cyl / 2;
      std::printf("      %d cylinders at %.0f rpm: loudest at %.0f Hz, firing frequency %.0f Hz\n", cyl, rpm, loudest, want);
      ok = ok && std::abs(loudest - want) < 0.5;
    }
    EngineSound e;
    e.rpm = 3000, e.load = 0;
    listen(e, rmsIdle);
    e.load = 1;
    listen(e, rmsPull);
    EngineSound m;
    m.electric = true, m.rpm = 6000, m.load = 0.6f;
    std::vector<float> x = listen(m, rms);
    double top = 0, whine = 0;
    for (double hz = 100; hz < 2000; hz += 5)
      if (double p = powerAt(x, hz); p > top) top = p, whine = hz;
    std::printf("      full throttle is %.1fx as loud as none; the motor at 6000 rpm whines at %.0f Hz (4 pole pairs: 400)\n",
                rmsPull / rmsIdle, whine);
    check(ok, "the engine note is loudest at the firing frequency, rpm / 60 x cylinders / 2");
    check(rmsPull > 1.8f * rmsIdle && std::abs(whine - 400) < 6, "load makes it louder; the electric motor whines at its electrical frequency");
  }

  // ---- record and replay: the inputs alone bring the whole run back
  {
    auto drive = [](World& w, int i) {  // somebody outside the world at the wheel, with a change of weather and of driver
      w.ego.external = i < 1500;
      w.ego.manual = i >= 1500 && i < 1700;
      Cmd c = w.expertCmd();
      c.steer += 0.02f * std::sin(i * 0.05f), c.accel -= 0.3f * (i % 400 < 60);
      w.ego.externalCmd = c;
      w.ego.manualCmd = Cmd{0.05f * std::sin(i * 0.03f), i % 200 < 120 ? 1.5f : -2.f};
      if (i == 900) {
        Weather rain;
        weatherByName("rain", rain);
        w.setWeather(rain);
      }
    };
    World a;
    a.carPreset = "sedan";
    a.init(1003, 30, 40, true, 6);
    RunRecorder rec;
    rec.begin(a, 30, 40);
    for (int i = 0; i < 2400; ++i) drive(a, i), rec.step(a), a.step();
    std::string path = (std::filesystem::temp_directory_path() / "fsd_selftest.fsdrun").string();
    bool saved = rec.run.save(path);
    RunPlayer play;
    bool loaded = play.run.load(path);
    std::filesystem::remove(path);
    World b;
    play.start(b);
    while (play.feed(b)) b.step();
    const Telemetry &ta = a.ego.dyn.telemetry(), &tb = b.ego.dyn.telemetry();
    bool same = a.ego.car.x == b.ego.car.x && a.ego.car.y == b.ego.car.y && a.ego.car.yaw == b.ego.car.yaw &&
                a.ego.car.v == b.ego.car.v && a.tracker.total() == b.tracker.total() && a.ego.odo == b.ego.odo &&
                ta.rpm == tb.rpm && ta.suspension[0] == tb.suspension[0] && ta.slipAngle[3] == tb.slipAngle[3];
    for (size_t i = 0; i < a.npcs.size(); ++i) same = same && a.npcs[i].s == b.npcs[i].s && a.npcs[i].v == b.npcs[i].v;
    for (size_t i = 0; i < a.peds.size(); ++i) same = same && a.peds[i].pos.x == b.peds[i].pos.x;
    std::printf("      2 minutes, %zu steps, %.0f m driven, %d takeovers; file %zu bytes a minute\n", rec.run.steps.size(),
                a.ego.odo, a.tracker.total(), rec.run.steps.size() * 23 / 2);
    check(saved && loaded && same, "a recorded run replays exactly: every car, pedestrian, takeover and the dynamic car's state");
  }
  return fails ? 1 : 0;
}

// `fsdsim telemetry run.fsdrun --out file.csv`: step a recorded run again and write what the
// dynamic car did at every step.
int runTelemetry(const char* runPath, const char* out) {
  RunPlayer play;
  if (!play.run.load(runPath)) {
    std::printf("can't read %s\n", runPath);
    return 1;
  }
  World w;
  play.start(w);
  if (!w.ego.dyn) {
    std::puts("this run used the kinematic car, which has no telemetry (drive with --car)");
    return 1;
  }
  FILE* f = std::fopen(out, "w");
  if (!f) {
    std::printf("can't write %s\n", out);
    return 1;
  }
  std::fprintf(f, "%s\n", telemetryCsvHeader());
  char row[1024];
  while (play.feed(w)) {
    w.step();
    telemetryCsvRow(w.ego.dyn.telemetry(), row, sizeof row);
    std::fprintf(f, "%s\n", row);
  }
  std::fclose(f);
  std::printf("%s: %zu rows, %.0f s, %.0f m driven, %d takeovers\n", out, play.run.steps.size(), w.t, w.ego.odo, w.tracker.total());
  return 0;
}

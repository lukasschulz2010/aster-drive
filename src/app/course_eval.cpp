// `fsdsim course`: the courses' rules driver drives generated roads and trails, no window.
#include <chrono>
#include <cmath>
#include <cstdio>
#include <set>
#include <string>
#include "course_drive.hpp"
#include "surface.hpp"
#include "terrain.hpp"

int runCourseEval(const std::string& kinds, int seedA, int seedB, float km, const std::string& car, const Weather& wx,
                  bool log) {
  std::vector<CourseKind> list;
  CourseKind k;
  const bool mix = kinds == "mix";  // each seed once, with its own kind, car and weather (conditionsOf)
  if (mix) list.push_back(CourseKind::Highway);
  else if (kinds == "all")
    for (int i = 0; i < COURSE_KINDS; ++i) list.push_back(CourseKind(i));
  else
    for (size_t a = 0; a <= kinds.size();) {  // one kind, or several with commas
      size_t b = std::min(kinds.find(',', a), kinds.size());
      std::string one = kinds.substr(a, b - a);
      if (!courseKindByName(one, k))
        return std::printf("no course kind '%s' (highway, urban, suburban, rural, mountain, offroad, all)\n", one.c_str()), 1;
      list.push_back(k), a = b + 1;
    }
  if (mix) std::printf("the course driver | seeds %d-%d | %.1f km each | each seed's own course, car and weather\n\n", seedA, seedB, km);
  else
    std::printf("the course driver | seeds %d-%d | %.1f km each | %s | %s\n\n", seedA, seedB, km, car.empty() ? "sedan (offroader off-road)" : car.c_str(),
                wx.name.c_str());
  std::printf("  %-9s %4s  %6s %6s %6s  %5s %5s %5s %5s %5s  %5s  %s\n", "course", "seed", "km", "min", "km/h", "coll", "lane", "off",
              "roll", "stuck", "lat g", "sections");
  int total[CE_KINDS] = {};
  double kmAll = 0, minAll = 0;
  int abandoned = 0, refused = 0;
  auto t0 = std::chrono::steady_clock::now();
  for (CourseKind kind : list)
    for (int sd = seedA; sd <= seedB; ++sd) {
      CourseWorld w;
      if (mix) {
        CourseConditions cc = conditionsOf(sd);
        kind = cc.kind;
        w.init({kind, (uint64_t)sd, km * 1000}, cc.car, cc.weather);
      } else {
        w.init({kind, (uint64_t)sd, km * 1000}, car, wx);
      }
      while (!w.finished && w.t < 60 * 30) w.step();
      const Course& c = *w.course;
      int zl[7] = {};
      for (auto& p : c.pts)
        if (p.s <= c.spec.length)
          for (int b = 0; b < 7; ++b) zl[b] += (p.zone >> b) & 1;
      char sec[160];
      std::snprintf(sec, sizeof sec, "bridge %d, tunnel %d, works %d, damaged %d, unmarked %d, unpaved %d, ramps %d m", zl[0], zl[1], zl[2],
                    zl[3], zl[4], zl[5], zl[6]);
      std::printf("  %-9s %4d  %6.2f %6.1f %6.1f  %5d %5d %5d %5d %5d  %5.2f  %s%s\n", courseKindName(kind), sd, w.odo / 1000, w.t / 60,
                  w.odo / std::max(1.0, w.t) * 3.6, w.counts[0], w.counts[1], w.counts[2], w.counts[3], w.counts[4], w.maxLatAccel / 9.81,
                  mix ? (w.carPreset + ", " + w.weather.name).c_str() : kind == CourseKind::Offroad ? "" : sec,
                  w.abandoned ? "  ABANDONED: could not get through" : !w.refused.empty() ? ("  stopped: " + w.refused).c_str() : w.finished ? "" : "  (ran out of time)");
      if (log)
        for (const CourseEvent& e : w.log)
          std::printf("EVENT %s %d t=%.1f s=%.0f %s %s\n", courseKindName(kind), sd, e.t, e.s, courseEventName(e.kind), e.what.c_str());
      for (int i = 0; i < CE_KINDS; ++i) total[i] += w.counts[i];
      kmAll += w.odo / 1000, minAll += w.t / 60, abandoned += w.abandoned, refused += !w.refused.empty();
    }
  double sec = std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count();
  std::printf("\n  all: %.1f km in %.0f simulated min; collision %d, lane %d, off road %d, rollover %d, stuck %d; %d abandoned, %d stopped as too steep (%.0f s wall clock)\n",
              kmAll, minAll, total[0], total[1], total[2], total[3], total[4], abandoned, refused, sec);
  return 0;
}

// `fsdsim course-test`: the generator's promises, and the course driver, checked.

int runCourseTest() {
  int fails = 0, checks = 0;
  auto check = [&](bool ok, const char* what) {
    ++checks, fails += !ok;
    std::printf("%s  %s\n", ok ? "PASS" : "FAIL", what);
  };
  const float gradeMax[COURSE_KINDS] = {0.04f, 0.06f, 0.08f, 0.08f, 0.10f, 0.35f};
  const float bankMax[COURSE_KINDS] = {0.06f, 0.0f, 0.03f, 0.06f, 0.08f, 0.12f};
  const float rMin[COURSE_KINDS] = {700, 12, 40, 120, 14, 12};
  bool gradeOk = true, bankOk = true, radiusOk = true, apartOk = true, smoothOk = true, bankIn = true, sameOk = true;
  bool softOk = true, bridgeOk = true, tunnelOk = true, coneOk = true, treeOk = true;
  int bridges = 0, tunnels = 0, works = 0, damaged = 0, unmarked = 0, ramps = 0, fords = 0;
  std::set<int> surfaces;
  for (int k = 0; k < COURSE_KINDS; ++k)
    for (int sd = 1; sd <= 8; ++sd) {
      Course c, again;
      c.build({CourseKind(k), (uint64_t)sd, 3000});
      again.build({CourseKind(k), (uint64_t)sd, 3000});
      for (size_t i = 0; i < c.pts.size(); ++i)
        sameOk = sameOk && c.pts[i].x == again.pts[i].x && c.pts[i].z == again.pts[i].z && c.pts[i].zone == again.pts[i].zone;
      const int N = (int)c.pts.size();
      for (int i = 0; i < N; ++i) {
        const CoursePoint& p = c.pts[i];
        gradeOk = gradeOk && std::abs(p.grade) <= gradeMax[k] + 1e-3f;
        bankOk = bankOk && std::abs(p.cross) <= bankMax[k] + 1e-4f;
        if (std::abs(p.curvature) > 1e-6f) radiusOk = radiusOk && 1 / std::abs(p.curvature) >= rMin[k] - 0.5f;
        if (k != (int)CourseKind::Offroad && std::abs(p.curvature) > 0.002f && std::abs(p.cross) > 0.01f)
          bankIn = bankIn && p.cross * p.curvature < 0;  // banked into the bend, never out of it
        if (k == (int)CourseKind::Offroad) {
          float lim = p.surface == dyn::MUD || p.surface == dyn::SNOW_DEEP ? 0.12f : p.surface == dyn::SAND ? 0.15f : p.surface == dyn::GRASS ? 0.18f : 0.35f;
          softOk = softOk && std::abs(p.grade) <= lim + 2e-3f;
          surfaces.insert(p.surface);
        }
        if (i > 0) {
          uint8_t z = p.zone, was = c.pts[i - 1].zone;
          bridges += (z & Z_BRIDGE) && !(was & Z_BRIDGE), tunnels += (z & Z_TUNNEL) && !(was & Z_TUNNEL);
          works += (z & Z_CONSTRUCTION) && !(was & Z_CONSTRUCTION), damaged += (z & Z_DAMAGED) && !(was & Z_DAMAGED);
          unmarked += (z & Z_UNMARKED) && !(was & Z_UNMARKED) && k != (int)CourseKind::Offroad, ramps += (z & Z_RAMP) && !(was & Z_RAMP);
        }
        // a bridge stands over a drop, a tunnel under cover
        if ((p.zone & Z_BRIDGE) && i > 8 && i + 8 < N && (c.pts[i - 8].zone & Z_BRIDGE) && (c.pts[i + 8].zone & Z_BRIDGE))
          bridgeOk = bridgeOk && p.z - c.natural(p.x, p.y) > 3;
        if ((p.zone & Z_TUNNEL) && i > 6 && i + 6 < N && (c.pts[i - 6].zone & Z_TUNNEL) && (c.pts[i + 6].zone & Z_TUNNEL))
          tunnelOk = tunnelOk && c.natural(p.x, p.y) - p.z > 6;
      }
      fords += k == (int)CourseKind::Offroad ? (int)c.water.size() : 0;
      // never crosses itself
      const float sep = 2 * (c.pts[0].edgeL + c.pts[0].shoulder) + 13;
      for (int i = 0; i < N; i += 5)
        for (int j = i + int(4 * sep) + 60; j < N; j += 5)
          apartOk = apartOk && dist2({c.pts[i].x, c.pts[i].y}, {c.pts[j].x, c.pts[j].y}) >= sep * sep;
      // the road surface has no steps: heights 10 cm apart along your lane differ by the grade (plus bumps)
      for (int i = 5; i < N - 5; i += 3) {
        const CoursePoint& p = c.pts[i];
        double lx = -std::sin(p.heading), ly = std::cos(p.heading), x = p.x + lx * p.egoLane, y = p.y + ly * p.egoLane;
        double dx = std::cos(p.heading) * 0.1, dy = std::sin(p.heading) * 0.1;
        double step = std::abs(c.height(x + dx, y + dy) - c.height(x, y));
        bool hole = false;
        for (const Pothole& o : c.holes) hole = hole || dist2(o.p, {(float)x, (float)y}) < (o.r + 0.2f) * (o.r + 0.2f);
        if (!hole) smoothOk = smoothOk && step < 0.1 * std::abs(p.grade) + 0.4 * p.rough + 0.004;
      }
      // cones stand off your lane by more than half a car; trees off the formation
      for (const Cone& q : c.cones) {
        int i;
        float l;
        if (!c.nearest(q.p.x, q.p.y, i, l)) continue;
        coneOk = coneOk && std::abs(l - c.pts[i].egoLane) > spec::HALF_W + 0.35f;
      }
      for (const Tree& q : c.trees) {
        int i;
        float l;
        if (!c.nearest(q.p.x, q.p.y, i, l)) continue;
        const CoursePoint& p = c.pts[i];
        treeOk = treeOk && (l > p.edgeL + p.shoulder + 1.5f || l < p.edgeR - p.shoulder - 1.5f);
      }
    }
  std::printf("      48 courses: %d bridges, %d tunnels, %d works, %d damaged stretches, %d unmarked, %d on-ramps, %d fords, %zu off-road surfaces\n",
              bridges, tunnels, works, damaged, unmarked, ramps, fords, surfaces.size());
  check(sameOk, "a seed is a course: built twice, identical");
  check(gradeOk, "no grade steeper than the kind allows (4% highway ... 10% mountain, 35% off-road)");
  check(softOk, "off-road climbs on soft ground stay gentle: mud and deep snow 12%, sand 15%, grass 18%");
  check(bankOk && bankIn, "banking within the kind's maximum, and always into the bend");
  check(radiusOk, "no bend tighter than the kind's minimum radius (hairpins 14 m)");
  check(apartOk, "a course never crosses or crowds itself");
  check(smoothOk, "the road surface has no steps: 10 cm along it changes height by the grade, plus bumps");
  check(bridgeOk && tunnelOk, "bridges stand more than 3 m over the ground, tunnels have more than 6 m of cover");
  check(coneOk && treeOk, "cones leave your lane room; trees stand off the road");
  check(bridges > 5 && tunnels > 3 && works > 10 && damaged > 10 && unmarked > 5 && ramps > 5 && fords > 5 && surfaces.size() >= 7,
        "every kind of section turns up");

  // ---- the physics agrees with the ground it is given
  {
    Course c;
    c.build({CourseKind::Mountain, 2, 3000});
    auto g = courseTerrain(c);
    // the ground's normal matches the road's grade and bank where it was designed
    double worst = 0;
    for (int i = 50; i < 2900; i += 37) {
      const CoursePoint& p = c.pts[i];
      if (p.rough > 0) continue;
      double x = p.x - p.egoLane * std::sin(p.heading), y = p.y + p.egoLane * std::cos(p.heading);
      dyn::Vec3 n = g->at(x, y).n;
      double along = -(n.x * std::cos(p.heading) + n.y * std::sin(p.heading)) / n.z;
      double across = -(-n.x * std::sin(p.heading) + n.y * std::cos(p.heading)) / n.z;
      worst = std::max({worst, std::abs(along - p.grade), std::abs(across - p.cross)});
    }
    std::printf("      the ground's slope under your lane against the design: worst %.4f\n", worst);
    check(worst < 0.004, "the physics feels the grade and bank the course was designed with");
  }
  // ---- grip and slopes: where glare ice won't let a car up, down or across, the driver
  // stops short and the run ends there, with no event; snow lets the offroader through a
  // road course it couldn't on ice
  {
    struct Case { CourseKind k; int seed; const char* car; const char* wx; bool stops; };
    const Case cases[] = {{CourseKind::Mountain, 2, "", "ice", true}, {CourseKind::Offroad, 4, "", "ice", true},
                          {CourseKind::Rural, 2, "", "ice", true}, {CourseKind::Mountain, 2, "offroader", "snow", false}};
    bool ok = true;
    for (const Case& q : cases) {
      CourseWorld w;
      Weather wx;
      weatherByName(q.wx, wx);
      w.init({q.k, (uint64_t)q.seed, 1500}, q.car, wx);
      while (!w.finished && w.t < 900) w.step();
      std::printf("      %s %d, %s, %s: %.2f km, %d events%s%s\n", courseKindName(q.k), q.seed, *q.car ? q.car : "default car", q.wx, w.odo / 1000,
                  w.total(), w.refused.empty() ? "" : ", stopped: ", w.refused.c_str());
      ok = ok && w.total() == 0 && !w.abandoned && (q.stops ? !w.refused.empty() : w.refused.empty() && w.s >= 1500);
    }
    check(ok, "on ice the driver stops short of slopes the tyres can't hold, with no event; in snow the offroader gets through");
  }
  // ---- the course driver: every kind, dry, no events; and a run repeats exactly
  {
    int events = 0;
    double km = 0;
    for (int k = 0; k < COURSE_KINDS; ++k)
      for (int sd = 11; sd <= 12; ++sd) {
        CourseWorld w;
        Weather dry;
        w.init({CourseKind(k), (uint64_t)sd, 2000}, "", dry);
        while (!w.finished && w.t < 900) w.step();
        events += w.total(), km += w.odo / 1000;
      }
    std::printf("      %.1f km on 12 courses (seeds 11-12, every kind), %d events\n", km, events);
    check(events == 0 && km > 23.5, "the course driver gets through every kind of course, dry, without an event");
    CourseWorld a, b;
    Weather rain;
    weatherByName("rain", rain);
    a.init({CourseKind::Highway, 5, 1500}, "electric", rain), b.init({CourseKind::Highway, 5, 1500}, "electric", rain);
    for (int i = 0; i < 1200; ++i) a.step(), b.step();
    check(a.car.x == b.car.x && a.car.v == b.car.v && a.traffic.size() == b.traffic.size() && a.traffic[3].s == b.traffic[3].s,
          "a course run with traffic repeats exactly");
  }
  std::printf("\n%d checks, %d failed\n", checks, fails);
  return fails ? 1 : 0;
}

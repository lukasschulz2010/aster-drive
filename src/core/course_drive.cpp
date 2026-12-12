#include "course_drive.hpp"
#include <algorithm>
#include <cmath>
#include "surface.hpp"
#include "world.hpp"  // obbOverlap

namespace {
constexpr float G = 9.81f;
const uint32_t COLOURS[] = {0x2F5D8C, 0xB03A2E, 0xE0E0DA, 0x1E1F22, 0x6B7B8C, 0xC9A227, 0x3F7F4F, 0x8C5A9E};

dyn::Environment envFor(const Weather& w) {
  dyn::Environment e;
  e.wetness = w.wetness, e.waterFilm = w.waterMm, e.temperature = w.tempC, e.snowCover = w.snowM;
  return e;
}

// Road surface after the weather has had its say: snow lies packed on anything firm.
int weathered(int surface, const Weather& w, bool tunnel) {
  if (tunnel || w.surface != dyn::SNOW_PACKED) return surface;
  return surface <= dyn::GRASS ? dyn::SNOW_PACKED : surface;
}
}  // namespace

// ------------------------------------------------------------------------------- set-up

void CourseWorld::init(const CourseSpec& spec, const std::string& carName, const Weather& w) {
  course = std::make_shared<Course>();
  course->build(spec);
  const bool off = spec.kind == CourseKind::Offroad;
  carPreset = carName.empty() ? (off ? "offroader" : "sedan") : carName;
  t = odo = 0, finished = abandoned = false, manual = external = false;
  refused.clear(), refuseFor = 0;
  expert = cmd = Cmd{}, steerBias = 0, useExpert = false, expertUntil = -1, takeovers = 0, slowFor = 0;
  laneShift=0; tows=0; faultCar=-1; brakeUntil=0;
  log.clear();
  for (int& c : counts) c = 0;
  stillFor = laneOutFor = coolDown = 0, inLane = true;
  maxLatAccel = 0;
  rng = Rng(spec.seed * 977 + 3 + (uint64_t)spec.kind);
  setWeather(w);
  // Start 20 m in, on your lane, at rest.
  CoursePoint p = course->at(20 - spec::CENTER_OFFSET);
  car = Car{};
  car.x = p.x - p.egoLane * std::sin(p.heading), car.y = p.y + p.egoLane * std::cos(p.heading), car.yaw = p.heading;
  dyn = DynCarBox{};
  dyn.create(carPreset, 1);
  dyn.place(car, ground.get());
  s = 20, lat = p.egoLane;
  traffic.clear(), rampsFed.clear();
  static const int cars[COURSE_KINDS] = {18, 8, 8, 8, 6, 0};
  spawnTraffic(cars[(int)spec.kind]);
}

void CourseWorld::setWeather(const Weather& w) {
  weather = w;
  ground = courseTerrain(*course, w.surface == dyn::SNOW_PACKED, w.wetness >= 0.5f);
}

Weather CourseWorld::weatherHere() const {
  Weather w = weather;
  const CoursePoint& p = course->pts[std::clamp(int(s / Course::STEP), 0, (int)course->pts.size() - 1)];
  if (p.zone & Z_TUNNEL) {  // dry, still and lit, whatever it is doing outside
    w.wetness = 0, w.waterMm = 0, w.windX = w.windY = 0, w.rain = 0, w.snowM = 0, w.surface = dyn::ASPHALT;
    w.white = 0, w.fog = std::min(w.fog, 0.1f), w.daylight = std::min(w.daylight, 0.45f);
    w.tempC = std::max(w.tempC, 2.f);
  }
  return w;
}

int CourseWorld::total() const {
  int n = 0;
  for (int c : counts) n += c;
  return n;
}

// ------------------------------------------------------------------------------- the expert

Cmd CourseWorld::expertCmd() {
  const Course& c = *course;
  const bool off = c.spec.kind == CourseKind::Offroad;
  const float v = std::max(0.f, car.v);
  const Weather wh = weatherHere();
  const dyn::Environment env = envFor(wh), envOut = envFor(weather);
  const float tyres = std::min(1.f, dyn.tyreGrip());

  // ---- steering: Stanley's law on the front axle, toward this lane's centre
  Vec2 f = dirOf(car.yaw), front = carPos(car) + f * spec::L;
  float sF = s + spec::L - spec::CENTER_OFFSET, latF = lat;
  {
    int i0 = std::clamp(int((sF - 25) / Course::STEP), 0, (int)c.pts.size() - 1), i1 = std::clamp(int((sF + 25) / Course::STEP), 0, (int)c.pts.size() - 1);
    float best = 1e9f;
    for (int i = i0; i <= i1; ++i) {
      float d2 = dist2(front, {c.pts[i].x, c.pts[i].y});
      if (d2 < best) {
        best = d2;
        const CoursePoint& p = c.pts[i];
        float along = (front.x - p.x) * std::cos(p.heading) + (front.y - p.y) * std::sin(p.heading);
        sF = p.s + along, latF = -(front.x - p.x) * std::sin(p.heading) + (front.y - p.y) * std::cos(p.heading);
      }
    }
  }
  CoursePoint pf = c.at(sF), pa = c.at(sF + 0.1f * v);
  float e = latF - pf.egoLane - laneShift;
  float steer = wrapAngle(pa.heading - car.yaw) + std::atan(-2.5f * e / (v + 1));
  steer = std::clamp(steer, -dyn.maxSteer(), dyn.maxSteer());

  // ---- speed: the most it can be doing at each point ahead, and what that means here
  float muOf[dyn::SURFACES], muOut[dyn::SURFACES];
  for (int k = 0; k < dyn::SURFACES; ++k)
    muOf[k] = (float)dyn::gripOf(k, 0, env).mu * tyres, muOut[k] = (float)dyn::gripOf(k, 0, envOut).mu * tyres;
  auto muAt = [&](const CoursePoint& p) {
    bool tunnel = p.zone & Z_TUNNEL;
    int surf = weathered(p.zone & Z_BRIDGE ? dyn::CONCRETE : p.surface, weather, tunnel);
    return tunnel ? muOf[surf] : muOut[surf];
  };
  const float muHere = muAt(c.at(s));
  float horizon = std::clamp(v * v / (2 * 0.5f) + 40, 60.f, 400.f), best = 1e9f;
  plan = CoursePlan{};
  plan.mu = muHere;
  for (float d = 0; d <= horizon; d += 2) {
    CoursePoint p = c.at(s + d);
    float mu = muAt(p), vt = p.limit, why = 0;
    if (!off) vt *= std::min(1.f, std::sqrt(mu / 0.7f));  // slower on a slippery road, as in the city
    float aLat = off ? std::min(2.0f, 0.25f * G * mu) : std::min(2.8f, 0.30f * G * mu);
    if (p.cross * p.curvature < 0) aLat += 0.8f * G * std::abs(p.cross);  // banked into the bend
    if (std::abs(p.curvature) > 1e-4f && std::sqrt(aLat / std::abs(p.curvature)) < vt)
      vt = std::sqrt(aLat / std::abs(p.curvature)), why = 1;
    if (p.rough > 0.005f && 0.35f / p.rough < vt) vt = std::max(2.5f, 0.35f / p.rough), why = 2;
    if (off) {
      static const float bySurface[dyn::SURFACES] = {14, 14, 11, 11, 9, 3.5f, 5, 6, 7, 5, 4};
      if (bySurface[p.surface] < vt) vt = bySurface[p.surface], why = 3;
      const float vDown = 5 * std::min(1.f, std::sqrt(mu / 0.6f));  // steep descents at a crawl, slower when slippery
      if (p.grade < -0.15f && vt > vDown) vt = vDown, why = 4;
    }
    if (!c.water.empty()) {
      double x = p.x - p.egoLane * std::sin(p.heading), y = p.y + p.egoLane * std::cos(p.heading);
      const float vWade = std::max(1.f, 2 * std::min(1.f, std::sqrt(mu / 0.5f)));  // wading: slower on slippery beds
      if (c.waterDepth(x, y) > 0.05 && vt > vWade) vt = vWade, why = 5;
    }
    // A descent is only driven if the tyres can hold the car still on it with some grip to
    // spare for steering: tan(slope) < 0.85 mu. One steeper is stopped short of.
    // Nor is a side slope the tyres can't hold the car on sideways (tan < 0.85 mu).
    float stopShort = 0;
    if (p.grade < -0.85f * mu || std::abs(p.cross) > 0.85f * mu) vt = 0, why = 6, stopShort = 5;
    // Braking to that point: a share k of the grip, helped by a climb; on a descent the
    // brakes first hold the car against the slope (g |grade|) and only what is left of
    // 0.85 mu g slows it.
    const float k = off ? 0.35f : 0.45f;
    float b = p.grade >= 0 ? k * G * mu + G * p.grade : std::min(k * G * mu, 0.85f * G * mu + G * p.grade);
    b = std::clamp(b, 0.3f, off ? 2.5f : 3.0f);
    float allow = std::sqrt(vt * vt + 2 * b * std::max(0.f, d - stopShort - 0.6f * v));
    if (allow < best) {
      static const char* whys[] = {"limit", "bend", "rough", "surface", "downhill", "water", "too steep"};
      best = allow, plan.lookS = d, plan.why = whys[(int)why], plan.tooSteep = why == 6;
    }
  }
  plan.vAllow = best;
  const float aMax = std::min(off ? 1.5f : 2.0f, 0.35f * G * muHere), hard = std::min(6.f, 0.8f * G * muHere);
  float a = std::clamp(1.0f * (best - v), -hard, aMax);

  // ---- the car ahead in your lane (IDM's interaction term)
  float gapBest = 1e9f, vLead = 0;
  for (const CourseCar& o : traffic)
    if (o.live && o.dir > 0 && o.s > s && std::abs(o.lat - lat) < 2.2f) {
      float gap = o.s - s - spec::LENGTH;
      if (gap < gapBest) gapBest = gap, vLead = o.v;
    }
  if (gapBest < 150) {
    const float bc = std::min(2.0f, 0.45f * G * muHere), T = 1.5f / std::min(1.f, std::sqrt(muHere / 0.7f));
    float sStar = 2 + v * T + v * (v - vLead) / (2 * std::sqrt(aMax * bc));
    float vr = std::max(best, 0.1f);
    float aIdm = aMax * (1 - std::pow(std::min(v / vr, 2.f), 4.f) - (sStar / std::max(gapBest, 0.1f)) * (sStar / std::max(gapBest, 0.1f)));
    a = std::min(a, std::max(aIdm, -hard));
    plan.leader = true;
  }

  // ---- rolling back down a climb the wheels can't manage: brake, don't spin
  if (car.v < -0.2f) a = -2.f;

  // ---- low range, for cars that have it: engaged at a crawl when the going gets hard
  if (dyn.hasLowRange() && v < 3) {
    bool hard = false;
    for (float d = 0; d < 40; d += 4) {
      CoursePoint p = c.at(s + d);
      hard = hard || std::abs(p.grade) > 0.15f || p.surface == dyn::MUD || p.surface == dyn::SAND || p.surface == dyn::ROCK ||
             p.surface == dyn::SNOW_DEEP;
    }
    dyn.setLowRange(off && hard);
  }
  return {steer, a};
}

// ------------------------------------------------------------------------------- traffic

float CourseWorld::laneCentre(const CoursePoint& p, int dir, int lane) const {
  if (p.lanes == 0) return 0;
  if (p.lanes == 1) return dir > 0 ? -p.laneW / 2 : p.laneW / 2;
  float off = p.median + (std::min(lane, 2) + 0.5f) * p.laneW;
  return dir > 0 ? -off : off;
}

void CourseWorld::poseOf(const CourseCar& o, float out[4]) const {
  CoursePoint p = course->at(o.s);
  out[0] = p.x - o.lat * std::sin(p.heading), out[1] = p.y + o.lat * std::cos(p.heading);
  out[2] = p.z + p.cross * o.lat;
  out[3] = p.heading + (o.dir < 0 ? PI_F : 0.f);
}

void CourseWorld::respawn(CourseCar& o, bool ahead) {
  const Course& c = *course;
  const CoursePoint& p0 = c.pts[0];
  for (int tries = 0; tries < 20; ++tries) {
    o.dir = p0.lanes == 0 ? 1 : rng.uniform() < 0.55f ? 1 : -1;
    o.lane = p0.lanes == 2 ? rng.below(2) : 0;
    float base = o.dir > 0 ? (ahead ? s + rng.uniform(150, 450) : s - rng.uniform(60, 200)) : s + rng.uniform(200, 600);
    if (base < 5 || base > c.length() - 5) continue;
    bool clear = std::abs(base - s) > 40 || o.dir < 0;
    for (const CourseCar& q : traffic)
      if (&q != &o && q.live && q.dir == o.dir && q.lane == o.lane && std::abs(q.s - base) < 30) clear = false;
    if (!clear) continue;
    CoursePoint p = c.at(base);
    o.live = true, o.s = base, o.v0 = p.limit * rng.uniform(0.85f, 1.03f), o.v = o.v0 * 0.8f;
    o.lat = o.latFrom = o.latTo = laneCentre(p, o.dir, o.lane), o.moveT = 1;
    o.color = COLOURS[rng.below(8)];
    return;
  }
  o.live = false;
}

void CourseWorld::spawnTraffic(int n) {
  traffic.assign(n, CourseCar{});
  for (int i = 0; i < n; ++i) respawn(traffic[i], i % 3 != 0);
}

bool CourseWorld::gapFor(const CourseCar& c, int lane) const {
  const CoursePoint p = course->at(c.s);
  const float target = laneCentre(p, c.dir, lane);
  auto ok = [&](float os, float ov) {
    if (os >= c.s) return os - c.s - spec::LENGTH >= std::max(6.f, 0.8f * c.v);
    // the car behind must be able to slow to the merging car's speed at 2 m/s2, with 1 s to spare
    return c.s - os - spec::LENGTH >= std::max(6.f, 1.0f * ov + std::max(0.f, ov * ov - c.v * c.v) / (2 * trafficBrake));
  };
  for (const CourseCar& o : traffic)
    if (&o != &c && o.live && o.dir == c.dir && std::abs(o.lat - target) < 2.f && !ok(o.s, o.v)) return false;
  if (c.dir > 0 && std::abs(lat - target) < 2.2f && !ok(s, car.v)) return false;  // you
  return true;
}

void CourseWorld::moveTraffic() {
  const Course& c = *course;
  const float mu = std::min(1.f, (float)dyn::gripOf(weathered(dyn::ASPHALT, weather, false), 0, envFor(weather)).mu);
  const float aT = std::min(1.5f, 0.35f * G * mu), bT = std::min(2.0f, 0.45f * G * mu), scale = std::min(1.f, std::sqrt(mu / 0.7f));
  trafficBrake = bT;
  for (CourseCar& o : traffic) {
    if (!o.live) continue;
    CoursePoint p = c.at(o.s);
    // what is in front: another car in the same lane, or you, or the end of a lane
    float gap = 1e9f, vl = 0;
    for (const CourseCar& q : traffic)
      if (&q != &o && q.live && q.dir == o.dir && std::abs(q.lat - o.lat) < 2.2f) {
        float d = (q.s - o.s) * o.dir - spec::LENGTH;
        if (d > -spec::LENGTH && d < gap) gap = std::max(d, 0.1f), vl = q.v;
      }
    if (o.dir > 0 && std::abs(lat - o.lat) < 2.2f && s > o.s) {
      float d = s - o.s - spec::LENGTH;
      if (d < gap) gap = std::max(d, 0.1f), vl = car.v;
    }
    // highway: an on-ramp's lane ends, and works close the inside lane
    if (o.dir > 0 && p.lanes == 2) {
      bool wantsOut = false;
      float endS = 1e9f;
      if (o.lane == 2) {
        wantsOut = true;
        for (float d = 0; d < 400 && endS > 1e8f; d += 5)
          if (!(c.at(o.s + d).zone & Z_RAMP)) endS = o.s + d - 40;
      } else if (o.lane == 0) {
        for (float d = 0; d < 300 && endS > 1e8f; d += 5)
          if (c.at(o.s + d).zone & Z_CONSTRUCTION) endS = o.s + d, wantsOut = true;
      }
      if (wantsOut && o.moveT >= 1 && gapFor(o, 1)) {
        o.latFrom = o.lat, o.latTo = laneCentre(p, 1, 1), o.moveT = 0, o.lane = 1, wantsOut = false;
      }
      if (wantsOut && endS - o.s - spec::HALF_L < gap) gap = std::max(endS - o.s - spec::HALF_L, 0.1f), vl = 0;
    }
    // IDM, at the limit or what the bend ahead allows
    float v0 = o.v0 * scale;
    for (float d = 0; d < 60; d += 10) {
      float k = std::abs(c.at(o.s + o.dir * d).curvature);
      if (k > 1e-4f) v0 = std::min(v0, std::sqrt(2.5f * mu / k + d * 2 * bT * 0.5f));
    }
    v0 = std::min(v0, p.limit * 1.05f);
    float sStar = 2 + o.v * 1.4f + o.v * (o.v - vl) / (2 * std::sqrt(aT * bT));
    float acc = aT * (1 - std::pow(o.v / std::max(v0, 0.1f), 4.f) - (gap < 1e8f ? (sStar / gap) * (sStar / gap) : 0));
    if (t<brakeUntil && &o-traffic.data()==faultCar) acc=std::min(acc,-6.8f);
    acc = std::max(acc, -std::min(8.f, G * mu));
    o.v = std::max(0.f, o.v + acc * DT);
    o.s += o.dir * o.v * DT;
    if (o.moveT < 1) {
      o.moveT = std::min(1.f, o.moveT + DT / 3);
      float k = o.moveT * o.moveT * (3 - 2 * o.moveT);
      o.lat = o.latFrom + (o.latTo - o.latFrom) * k;
    } else {
      o.lat = laneCentre(c.at(o.s), o.dir, o.lane);
    }
    // keep the traffic around you
    bool gone = o.s < 2 || o.s > c.length() - 2 || (o.dir > 0 && o.s < s - 300) || (o.dir < 0 && o.s < s - 150) ||
                o.s > s + 900;
    if (gone) respawn(o, true);
  }
  // cars come down each on-ramp as you near it (once per ramp)
  for (float d = 80; d < 200; d += 1)
    if ((c.at(s + d).zone & Z_RAMP) && !(c.at(s + d - 1).zone & Z_RAMP)) {
      float start = std::round(s + d);
      bool fed = false;
      for (float r : rampsFed) fed = fed || std::abs(r - start) < 5;
      if (fed) break;
      rampsFed.push_back(start);
      for (int k = 0; k < 2; ++k)
        for (CourseCar& o : traffic)
          if (!o.live || (o.dir > 0 && o.s < s - 250)) {
            CoursePoint p = c.at(s + d + 5 + 25 * k);
            o = CourseCar{};
            o.live = true, o.dir = 1, o.lane = 2, o.s = s + d + 5 + 25 * k, o.v0 = p.limit, o.v = 0.7f * p.limit;
            o.lat = o.latFrom = o.latTo = laneCentre(p, 1, 2), o.color = COLOURS[rng.below(8)];
            break;
          }
      break;
    }
}

// ------------------------------------------------------------------------------- stepping

void CourseWorld::event(int kind, const std::string& what) {
  const bool byNet = netDriving();
  if (byNet) ++takeovers, expertUntil = t + TAKEOVER;  // the "human" takes over
  log.push_back({kind, t, s, what, byNet});
  counts[kind]++;
  // Towing the car on 5 m at a time through a place it cannot drive would count the same
  // failure over and over: three events within 40 m end the run instead. Only the course
  // driver's own events count: they say the car can't get through; the network's say the
  // network can't, which is what takeovers count.
  if (byNet) return;
  int near = 0;
  for (const CourseEvent& e : log) near += !e.byNet && std::abs(e.s - s) < 40 && e.kind != CE_LANE;
  if (near >= 3 && kind != CE_LANE) finished = abandoned = true;
}

void CourseWorld::recover() {
  laneShift=0; ++tows;
  // As a tow truck would: back on your lane a little further on, at rest.
  const Course& c = *course;
  float sr = std::min(s + 5, c.length() - 1);
  CoursePoint p = c.at(sr - spec::CENTER_OFFSET);
  car = Car{};
  car.x = p.x - p.egoLane * std::sin(p.heading), car.y = p.y + p.egoLane * std::cos(p.heading), car.yaw = p.heading;
  dyn.place(car, ground.get());
  s = sr, lat = p.egoLane;
  for (CourseCar& o : traffic)
    if (o.live && std::abs(o.s - s) < 30) respawn(o, true);
  stillFor = 0, coolDown = 2;
}

void CourseWorld::step() {
  if (finished || !course) return;
  const Course& c = *course;
  Cmd ex = expertCmd();
  expert = ex;
  cmd = manual ? manualCmd : netDriving() && !useExpert ? externalCmd : ex;
  Cmd act = cmd;
  act.steer += steerBias;
  dyn.step(car, act, DT, weatherHere(), ground.get());
  t += DT;
  odo += car.v * DT;

  // where you are: the nearest point of the road within 30 m of where you were
  Vec2 mid = carCentre(car);
  {
    int i0 = std::clamp(int((s - 30) / Course::STEP), 0, (int)c.pts.size() - 1), i1 = std::clamp(int((s + 30) / Course::STEP), 0, (int)c.pts.size() - 1);
    float best = 1e9f;
    for (int i = i0; i <= i1; ++i) {
      float d2 = dist2(mid, {c.pts[i].x, c.pts[i].y});
      if (d2 < best) {
        best = d2;
        const CoursePoint& p = c.pts[i];
        s = p.s + (mid.x - p.x) * std::cos(p.heading) + (mid.y - p.y) * std::sin(p.heading);
        lat = -(mid.x - p.x) * std::sin(p.heading) + (mid.y - p.y) * std::cos(p.heading);
      }
    }
  }
  moveTraffic();
  const Telemetry& tel = dyn.telemetry();
  maxLatAccel = std::max(maxLatAccel, std::abs(tel.ay));

  if (s >= c.spec.length) {
    finished = true;
    return;
  }
  coolDown = std::max(0.f, coolDown - DT);
  if (coolDown > 0) return;
  const CoursePoint p = c.at(s);
  // rolled over
  float centre[3], yaw, pitch, roll;
  dyn.pose(centre, yaw, pitch, roll);
  if (dyn.rolledOver() || std::abs(roll) > 1.2f) return event(CE_ROLLOVER, ""), recover();
  // off the road: past the shoulder, into the median, or off a bridge
  float outL = p.edgeL + p.shoulder, outR = p.edgeR - p.shoulder;
  if (lat > outL + 0.3f || lat < outR - 0.3f || (p.median > 0 && lat > -p.median + 0.2f))
    return event(CE_OFF_ROAD, p.zone & Z_BRIDGE ? "off a bridge" : p.zone & Z_TUNNEL ? "tunnel wall" : ""), recover();
  // out of your lane (counted once until you are back in it for 2 s)
  if (p.lanes > 0) {
    bool out = std::abs(lat - p.egoLane - laneShift) > p.laneW / 2;
    if (out && inLane) event(CE_LANE, ""), inLane = false, laneOutFor = 0;
    if (!out) laneOutFor += DT;
    if (!inLane && laneOutFor > 2) inLane = true;
  }
  // collisions: other cars, cones, trees
  for (CourseCar& o : traffic) {
    if (!o.live || std::abs(o.s - s) > 8) continue;
    float q[4];
    poseOf(o, q);
    if (obbOverlap(mid, car.yaw, {q[0], q[1]}, q[3], spec::HALF_L, spec::HALF_W)) {
      event(CE_COLLISION, o.dir > 0 ? (o.s > s ? "car ahead" : "car behind") : "oncoming car");
      o.live = false;
      return recover();
    }
  }
  // a round thing of radius r against the car's box
  auto hits = [&](Vec2 q, float r) {
    Vec2 d = q - mid, fw = dirOf(car.yaw);
    return std::abs(dot(d, fw)) < spec::HALF_L + r && std::abs(dot(d, rightOf(fw))) < spec::HALF_W + r;
  };
  for (const Cone& k : c.cones)
    if (dist2(k.p, mid) < 16 && hits(k.p, 0.18f)) return event(CE_COLLISION, "cone"), recover();
  for (const Tree& k : c.trees)
    if (dist2(k.p, mid) < 25 && hits(k.p, k.r)) return event(CE_COLLISION, "tree"), recover();
  // stuck: not moving while the road says go
  // stuck: 15 s without covering 2 m while the road says go (a crawl through mud is not stuck)
  if (plan.vAllow > 1.5f && !plan.leader && car.v < 0.5f) {
    if (stillFor == 0) stillFrom = s;
    stillFor += DT;
    if (s - stillFrom > 2) stillFor = 0;
  } else {
    stillFor = 0;
  }
  if (stillFor > 15) return event(CE_STUCK, surfaceName(p.surface)), recover();
  // hesitating (the network): for 4 s, under 1.5 m/s and asking for next to no drive (under
  // 0.3 m/s2) where the course driver would ask for some (over 0.8). Judged by the decision,
  // not the speed: in mud on a climb the course driver crawls too, with its foot down.
  if (netDriving() && car.v < 1.5f && expert.accel > 0.8f && externalCmd.accel < 0.3f && plan.vAllow > 3 && !plan.leader)
    slowFor += DT;
  else slowFor = 0;
  if (slowFor > 4) return slowFor = 0, event(CE_HESITATED, surfaceName(p.surface));
  // Too steep for the grip: stopped short of a descent the tyres couldn't hold the car on,
  // or standing on a climb the driven wheels can't manage. A careful driver goes no further:
  // the run ends there, without an event.
  const int surfHere = weathered(p.zone & Z_BRIDGE ? dyn::CONCRETE : p.surface, weather, p.zone & Z_TUNNEL);
  // (or one near the limit that it has stood on for 8 s without getting anywhere: past the
  // peak of the tyre's curve even idle creep spins the wheels)
  const float needs = p.grade + (float)dyn::surfaceInfo(surfHere).rollRes, can = dyn.climbLimit(plan.mu);
  const bool cantClimb = needs > 0.9f * can || (stillFor > 8 && needs > 0.6f * can);
  if (car.v < 0.3f && (cantClimb || (plan.tooSteep && plan.lookS < 25))) refuseFor += DT;
  else refuseFor = 0;
  if (refuseFor > 3 && !manual) {
    const CoursePoint q = cantClimb ? p : c.at(s + plan.lookS);
    const bool tunnel = q.zone & Z_TUNNEL;
    const int surf = weathered(q.zone & Z_BRIDGE ? dyn::CONCRETE : q.surface, weather, tunnel);
    const float mu = (float)dyn::gripOf(surf, 0, envFor(tunnel ? weatherHere() : weather)).mu * std::min(1.f, dyn.tyreGrip());
    char msg[160];
    const bool sideways = !cantClimb && std::abs(q.cross) > 0.85f * mu && q.grade >= -0.85f * mu;
    std::snprintf(msg, sizeof msg, "%.0f%% %s on %s is more than the grip (mu %.2f) allows", std::abs(sideways ? q.cross : q.grade) * 100,
                  cantClimb ? "up" : sideways ? "across" : "down", surfaceName(surf), mu);
    refused = msg, finished = true;
  }
}

CourseConditions conditionsOf(int seed) {
  Rng r(uint64_t(seed) * 0xD1B54A32D192ED03ull + 17);
  CourseConditions c;
  c.kind = CourseKind(seed % COURSE_KINDS);
  static const char* cars[] = {"sedan", "hatchback", "electric", "offroader"};
  c.car = c.kind == CourseKind::Offroad ? "offroader" : cars[r.below(4)];
  drawWeather(r, c.weather);
  return c;
}

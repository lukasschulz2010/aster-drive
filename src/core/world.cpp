#include "world.hpp"

namespace {
constexpr float HL = spec::HALF_L, HW = spec::HALF_W;

// Intelligent Driver Model (Treiber, Hennecke & Helbing 2000). gap: front bumper to the
// leader's rear (1e9 if none); dv = v - vLead. Red lights, stop lines and pedestrians are
// fed in as stopped "cars", so one formula does all the braking.
float idm(float v, float v0, float gap, float dv, float a = 1.5f, float b = 2.0f) {
  const float T = 1.5f, s0 = 2.0f;
  v0 = std::max(v0, 0.5f);
  float sStar = s0 + std::max(0.f, v * T + v * dv / (2 * std::sqrt(a * b)));
  float r = sStar / std::max(gap, 0.1f);
  return a * (1 - std::pow(v / v0, 4.f) - r * r);
}

const uint32_t CAR_COLORS[] = {0x2B4C7E, 0xB22222, 0x3C3C3C, 0xD9D9D9, 0x1F6F50,
                               0x8A8F96, 0x6B2E2E, 0xC8A951, 0x24384F, 0x5A3E7A};
const uint32_t SHIRTS[] = {0xD94F3D, 0x3D7DD9, 0x3DA66B, 0xE0B13A, 0x8E44AD, 0x2C3E50, 0xE67E22, 0xECF0F1};
template <class T, size_t N>
constexpr int countOf(const T (&)[N]) {
  return (int)N;
}
}  // namespace

bool obbOverlap(Vec2 ca, float ya, Vec2 cb, float yb, float hl, float hw) {
  Vec2 fa = dirOf(ya), fb = dirOf(yb);
  Vec2 axes[4] = {fa, rightOf(fa), fb, rightOf(fb)};
  Vec2 d = cb - ca;
  for (Vec2 ax : axes) {
    float ra = hl * std::abs(dot(fa, ax)) + hw * std::abs(dot(rightOf(fa), ax));
    float rb = hl * std::abs(dot(fb, ax)) + hw * std::abs(dot(rightOf(fb), ax));
    if (std::abs(dot(d, ax)) > ra + rb) return false;
  }
  return true;
}

int Tracker::update(double t, float dt, float v, bool collided, bool departed, bool ranRed, float expertAccel) {
  if (expertDriving(t)) {
    stillFor = slowFor = 0;
    return -1;
  }
  stillFor = v < 0.1f ? stillFor + dt : 0.f;
  slowFor = v < HESITATE_V && expertAccel >= HESITATE_ACCEL ? slowFor + dt : 0.f;
  int k = collided         ? COLLISION
          : departed       ? LANE_DEPARTURE
          : ranRed         ? RED_LIGHT
          : slowFor > HESITATE_FOR ? HESITATED
          : stillFor > 45.f ? STUCK
                            : -1;
  if (k < 0) return -1;
  log.push_back({k, t});
  ++counts[k];
  expertUntil = t + 15.0;  // the rules take over from here
  stillFor = slowFor = 0;
  return k;
}

// ---------------------------------------------------------------- setup

void World::init(uint64_t sd, int nNpc, int nPed, bool withEgo, int rules, bool metro) {
  destination=-1; impacts=exits=redRuns=0; outside=parking=false; tows=0; faultCar=-1; brakeUntil=0; mistakes=0;
  seed = sd;
  rng = Rng(sd * 7919 + 17);
  t = 0;
  city.build(sd, metro);
  reservation.assign(city.lanes.size(), -1);
  npcs.assign(nNpc, Npc{});
  peds.assign(nPed, Ped{});
  tracker = Tracker{};
  npcRedRuns = npcRespawns = 0;
  hasEgo = withEgo;
  ego = Ego{};
  ego.rules = rules;
  if (mixConditions) cityConditionsOf(int(sd), carPreset, weather);
  setWeather(weather);
  if (hasEgo) spawnEgo();
  for (int i = 0; i < nNpc; ++i) respawnNpc(i);
  for (auto& p : peds) respawnPed(p);
  buildViews();
}

bool World::clearAround(Vec2 p, float r, int except) const {
  for (int j = 0; j < (int)npcs.size(); ++j)
    if (j != except && npcs[j].live && dist2(npcPose(j).p, p) < r * r) return false;
  if (hasEgo && ego.route.city && dist2(carCentre(ego.car), p) < r * r) return false;
  return true;
}

void World::respawnNpc(int i) {
  Npc& n = npcs[i];
  for (auto& r : reservation)
    if (r == i) r = -1;
  n.live = false;
  for (int tries = 0; tries < 300; ++tries) {
    int lane = city.streetLanes[rng.below((int)city.streetLanes.size())];
    const Lane& L = city.lanes[lane];
    float s = rng.uniform(6.f, L.length - 14.f);
    Vec2 p = L.at(s).p;
    if (!clearAround(p, 14.f, i)) continue;
    if (hasEgo && tries < 200 && dist2(p, carCentre(ego.car)) < 50.f * 50.f) continue;
    n.route.reset(&city, lane);
    n.s = s;
    n.prevFront = s + HL;
    n.v = 0;
    n.stillFor = 0;
    n.mem = {};
    n.v0 = rng.uniform(10.5f, SPEED_LIMIT);
    n.color = CAR_COLORS[rng.below(countOf(CAR_COLORS))];
    n.route.extendRandom(rng, n.s + 150);
    n.live = true;
    return;
  }
}

void World::respawnPed(Ped& p) {
  p = Ped{};
  do p.at = rng.below((int)city.walkV.size());
  while(city.walkV[p.at].edges.empty());
  p.pos = city.walkV[p.at].p;
  p.speed = rng.uniform(1.2f, 1.5f);
  p.color = SHIRTS[rng.below(countOf(SHIRTS))];
}

void World::spawnEgo() {
  int lane = city.streetLanes[rng.below((int)city.streetLanes.size())];
  Sample q = city.lanes[lane].at(10.f);
  ego.route.reset(&city, lane);
  ego.s = 10;
  ego.car = Car{q.p.x, q.p.y, q.heading, 0, 0};
  ego.prevFront = ego.s + spec::FRONT_OFFSET;
  ego.lat = 0;
  ego.mem = {};
  ego.route.extendRandom(rng, ego.s + 250);
  if (!carPreset.empty() && ego.dyn.create(carPreset, 1)) ego.dyn.place(ego.car);
}

std::string World::defaultCar;
Weather World::defaultWeather;
bool World::mixConditions = false;

void cityConditionsOf(int seed, std::string& car, Weather& weather) {
  Rng r(uint64_t(seed) * 0xA24BAED4963EE407ull + 29);  // not the courses' stream
  static const char* cars[] = {"sedan", "hatchback", "electric", "offroader"};
  car = cars[r.below(4)];
  drawWeather(r, weather);
}

void World::setWeather(const Weather& w) {
  weather = w;
  caution = Caution{};
  if (carPreset.empty()) return;  // the kinematic car has no tyres: weather changes nothing
  // What the road can give, m/s2. Ordinary driving uses about a third of it; on a dry road
  // that is more than the comfortable values, so nothing changes until grip is short.
  DynCarBox car = ego.dyn;
  if (!car) car.create(carPreset, 1);
  const float mu = roadFriction(w) * std::min(1.f, car.tyreGrip()), grip = mu * 9.81f;
  caution.a = std::min(caution.a, 0.35f * grip);
  caution.b = std::min(caution.b, 0.45f * grip);
  // Bends get the widest margin. The following model tracks a falling target speed loosely
  // (it brakes in earnest only once 20% over it), so it arrives at a bend faster than
  // planned; with grip to spare that passes unnoticed, on ice it is the whole margin.
  caution.bCorner = std::min(caution.bCorner, 0.21f * grip);
  caution.aLat = std::min(caution.aLat, 0.26f * grip);
  caution.yellow = std::min(caution.yellow, 0.6f * grip);
  caution.hard = std::min(caution.hard, grip);
  // Never so fast that a light turning yellow leaves no choice: stopping at `yellow` must take
  // no longer than the yellow lasts, v <= 2 x yellow x 3 s. Dry, that is above the limit.
  caution.vScale = std::min(std::sqrt(std::min(1.f, mu / 0.7f)), 2 * caution.yellow * Signal::YELLOW_T / SPEED_LIMIT);
  caution.gapT = 5.f * std::sqrt(1.5f / caution.a);
}

// The tow truck: only when the car is so far off its route that it can't be tracked.
void World::tow() {
  ++tows;
  Sample q = ego.route.at(ego.s);
  ego.car = Car{q.p.x, q.p.y, q.heading, 0, 0};
  ego.lat = 0;
  if (ego.dyn) ego.dyn.place(ego.car);
}

// ---------------------------------------------------------------- what drivers see

AgentView World::viewOf(int id, const Route& R, double sC, float v) const {
  int k = R.indexAt(sC);
  AgentView a;
  a.id = id;
  a.lane = R.lanes[k];
  a.s = float(sC - R.start[k]);
  a.v = v;
  a.prevLane = k > 0 ? R.lanes[k - 1] : -1;
  if (!city.lanes[a.lane].connector && k + 1 < (int)R.lanes.size()) a.nextConn = R.lanes[k + 1];
  Sample q = R.at(sC);
  a.p = q.p;
  a.yaw = q.heading;
  return a;
}

void World::buildViews() {
  views.clear();
  for (int i = 0; i < (int)npcs.size(); ++i)
    if (npcs[i].live) views.push_back(viewOf(i, npcs[i].route, npcs[i].s, npcs[i].v));
  if (hasEgo && std::abs(ego.lat) < 2.5f) {  // way out of lane, traffic can't place you
    AgentView a = viewOf(EGO, ego.route, ego.s + spec::CENTER_OFFSET, ego.car.v);
    a.p = carCentre(ego.car);
    a.yaw = ego.car.yaw;
    views.push_back(a);
  }
}

// A connector is claimed until its holder has driven out of it.
void World::cleanReservations() {
  for (int c = 0; c < (int)reservation.size(); ++c) {
    int r = reservation[c];
    if (r < 0) continue;
    bool ok = false;
    for (auto& a : views) {
      if (a.id != r) continue;
      ok = a.lane == c || (a.lane == city.lanes[c].from && a.nextConn == c) || (a.prevLane == c && a.s < HL);
      break;
    }
    if (!ok) reservation[c] = -1;
  }
}

bool World::findLeader(int who, const Route& R, double sC, double sF, float& gap, float& vLead, int& kLead) const {
  gap = 1e9f;
  vLead = 0;
  kLead = -1;
  int i0 = R.indexAt(sC), iEnd = std::min((int)R.lanes.size(), i0 + 5);
  for (auto& a : views) {
    if (a.id == who) continue;
    for (int k = i0; k < iEnd; ++k) {
      int lk = R.lanes[k];
      bool match = a.lane == lk;
      if (!match) {  // a car that has just split off our lane into a sibling connector
        const Lane &A = city.lanes[a.lane], &K = city.lanes[lk];
        match = A.connector && K.connector && A.from == K.from && a.s < 10.f;
      }
      if (!match) continue;
      double ac = R.start[k] + a.s;
      if (ac > sC) {
        float g = float(ac - HL - sF);
        if (g < gap) {
          gap = std::max(g, 0.1f);
          vLead = a.v;
          kLead = k;
        }
      }
      break;
    }
  }
  return kLead >= 0;
}

// Constant-velocity prediction of every pedestrian over 2 s against the next 40 m of path.
float World::pedGap(const Route& R, double sFront, Vec2 me) const {
  Vec2 path[40];
  bool sampled = false;
  float best = 1e9f;
  for (auto& p : peds) {
    if (dist2(p.pos, me) > 48.f * 48.f) continue;
    if (!sampled) {
      for (int d = 0; d < 40; ++d) path[d] = R.at(sFront + d).p;
      sampled = true;
    }
    for (int k = 0; k <= 4; ++k) {
      Vec2 pp = p.pos + p.vel * (0.5f * k);
      for (int d = 0; d < 40 && d < best; ++d)
        if (dist2(path[d], pp) < 1.7f * 1.7f) {  // half a car width + a person + margin
          best = (float)d;
          break;
        }
    }
  }
  return best < 1e8f ? std::max(best - 1.f, 0.1f) : 1e9f;
}

// The fastest speed now that can still make every bend in the next 40 m.
float World::cornerSpeed(const Route& R, double s, float vMax) const {
  const float A_LAT = caution.aLat, B = caution.bCorner;  // dry: a third of grip; comfortable braking
  float v = vMax;
  for (int d = 0; d < (city.metro?115:40); ++d) {
    float k = std::abs(R.at(s + d).curvature);
    if (k < 1e-4f) continue;
    float vb = std::sqrt(A_LAT / k);
    v = std::min(v, std::sqrt(vb * vb + 2 * B * d));
  }
  return v;
}

// ---------------------------------------------------------------- junctions

bool World::occupied(int conn, int who) const {
  for (auto& a : views)
    if (a.id != who && (a.lane == conn || (a.prevLane == conn && a.s < HL))) return true;
  return false;
}

// Unprotected left: is any oncoming car that would cross our path less than T seconds away?
bool World::oncomingWithin(int conn, int who, float T) const {
  const Lane& c = city.lanes[conn];
  int opp = city.nodes[c.node].inLane[(c.inDir + 2) % 4];
  if (opp < 0) return false;
  float L = city.lanes[opp].length;
  bool notGreen = city.lightAt(opp, t) != Light::Green;
  for (auto& a : views) {
    if (a.id == who || a.lane != opp) continue;
    // A car waiting at the far stop line to go straight or turn right has right of way over
    // our left; any other stopped car isn't coming.
    bool waitingAtLine = a.v < 0.5f && !notGreen && L - (a.s + HL) < 3.f && a.nextConn >= 0 &&
                         city.lanes[a.nextConn].turn != LEFT;
    if (a.v < 0.5f && !waitingAtLine) continue;
    if (notGreen) {  // on yellow, oncoming cars that have decided to stop aren't coming
      const JunctionMemory& m = a.id == EGO ? ego.mem : npcs[a.id].mem;
      if (m.lane == opp && m.yellowSeen && !m.yellowGo) continue;
    }
    if (a.nextConn >= 0 && std::find(c.conflicts.begin(), c.conflicts.end(), a.nextConn) == c.conflicts.end())
      continue;
    if (waitingAtLine || (L - (a.s + HL)) / a.v < T) return true;
  }
  return false;
}

// Don't block the box: enter only if there's room on the far side.
bool World::exitHasSpace(int lane, int who) const {
  for (auto& a : views)
    if (a.id != who && a.lane == lane && a.s - HL < 9.f && a.v < 3.f) return false;
  return true;
}

bool World::nobodyMovingAt(int node) const {
  for (auto& a : views) {
    if (a.id == EGO) continue;
    const Lane& L = city.lanes[a.lane];
    bool near = L.node == node && (L.connector || L.length - a.s < 12.f);
    if (near && a.v > 0.1f) return false;
  }
  return true;
}

// May `who` drive from street lane `in` into connector `conn`? d: front bumper to stop line.
// Lights (level 3+), junction claims (3+), unprotected-left gaps (4+), deadlock break (6).
bool World::mayEnter(int who, int in, int conn, float d, float v, JunctionMemory& m, int level,
                     bool breakDeadlock, bool* lightStop) {
  if (lightStop) *lightStop = false;
  if (m.lane != in) m = JunctionMemory{in, false, false, false};
  const Lane& L = city.lanes[in];
  if (level >= 3 && L.signal >= 0) {
    const Signal& S = city.signals[L.signal];
    Light li = S.at(t, L.phase);
    bool stop = false;
    if (li == Light::Green) {
      m.yellowSeen = m.sneak = false;
    } else {
      if (!m.yellowSeen) {  // the dilemma zone (Gazis et al. 1960): decide once, then stick to it
        m.yellowSeen = true;
        // Waiting at the line to turn left as it goes yellow: oncoming traffic stops now, so
        // go once the junction is clear, as drivers do at unprotected lefts.
        m.sneak = li == Light::Yellow && d < 2.f && v < 1.f && city.lanes[conn].turn == LEFT;
        m.yellowGo = li == Light::Yellow && (m.sneak || v * v / (2 * std::max(d, 0.1f)) > caution.yellow);
      }
      if (m.sneak) {  // only while there's time to cross the line before red
        if (reservation[conn] != who && (li != Light::Yellow || S.timeLeft(t, L.phase) < 0.9f)) m.yellowGo = false;
        // On a slippery road pulling away takes longer than the yellow may have left: go only
        // if the line can be reached in time at the acceleration the road allows.
        if (caution.a < 1.5f && li == Light::Yellow && d > 0 &&
            S.timeLeft(t, L.phase) < (std::sqrt(v * v + 2 * caution.a * d) - v) / caution.a + 0.5f)
          m.yellowGo = false;
      } else if (m.yellowGo && v < 1.f && d > 0.5f) {
        m.yellowGo = false;  // stopped short after all
      }
      stop = !m.yellowGo;
    }
    if (stop) {
      if (reservation[conn] == who) reservation[conn] = -1;
      if (lightStop) *lightStop = true;
      return false;
    }
  }
  if (level < 3) return true;
  if (reservation[conn] == who) return true;
  if (d > std::max(30.f, v * v / (2 * caution.b) + 8.f)) return true;  // too early to claim the junction
  if (!breakDeadlock) {
    for (int k : city.lanes[conn].conflicts) {
      if (reservation[k] >= 0 && reservation[k] != who) return false;
      if (occupied(k, who)) return false;
    }
    if (level >= 4 && !(city.metro && L.node==12) && city.lanes[conn].turn == LEFT && oncomingWithin(conn, who, caution.gapT)) return false;
    if (level >= 5)  // someone is already walking across our path: wait at the line, not in the crosswalk
      for (int e : city.lanes[conn].crosswalks)
        for (auto& p : peds)
          if (p.walking && p.edge == e && !pedPassed(conn, e, p)) return false;
    if (!exitHasSpace(city.lanes[conn].to, who)) return false;
  }
  reservation[conn] = who;
  return true;
}

// Has this pedestrian already walked past where the turn crosses their crosswalk? Then
// drivers go behind them, rather than wait until they reach the far kerb.
bool World::pedPassed(int conn, int edge, const Ped& p) const {
  const WalkEdge& E = city.walkE[edge];
  Vec2 a = city.walkV[E.a].p, ab = city.walkV[E.b].p - a;
  float L = len(ab);
  Vec2 u = ab * (1.f / L);
  float best = 1e9f, sX = 0;
  for (const Sample& q : city.lanes[conn].pts) {
    float off = std::abs(cross(u, q.p - a));
    if (off < best) best = off, sX = dot(u, q.p - a);
  }
  float sP = dot(u, p.pos - a), sign = p.target == E.b ? 1.f : -1.f;
  return (sP - sX) * sign > 2.5f;  // half a car plus a margin behind them
}

bool World::redCrossed(const Route& R, double prevFront, double front) const {
  int i = R.indexAt(prevFront), j = R.indexAt(front);
  for (int k = i; k < j; ++k)
    if (!city.lanes[R.lanes[k]].connector && city.lightAt(R.lanes[k], t) == Light::Red) return true;
  return false;
}

// ---------------------------------------------------------------- agents

void World::updatePed(Ped& p) {
  if (p.walking) {
    Vec2 tgt = city.walkV[p.target].p, d = tgt - p.pos;
    float L = len(d);
    if (L <= p.speed * DT) {
      p.pos = tgt;
      p.cameFrom = p.at;
      p.at = p.target;
      p.walking = false;
      p.vel = {};
      p.edge = -1;
    } else {
      p.vel = d * (p.speed / L);
      p.pos = p.pos + p.vel * DT;
    }
    return;
  }
  const auto& V = city.walkV[p.at];
  auto other = [&](int e) {
    const WalkEdge& E = city.walkE[e];
    return E.a == p.at ? E.b : E.a;
  };
  if (p.edge < 0) {
    p.edge = V.edges[rng.below((int)V.edges.size())];
    for (int tries = 0; tries < 4 && V.edges.size() > 1 && other(p.edge) == p.cameFrom; ++tries)
      p.edge = V.edges[rng.below((int)V.edges.size())];
    p.jay = rng.uniform() < 0.05f;
  }
  const WalkEdge& E = city.walkE[p.edge];
  bool go = true;
  if (E.crosswalk) {
    const Signal& S = city.signals[city.nodes[E.node].signal];
    float need = dist(city.walkV[E.a].p, city.walkV[E.b].p) / p.speed + 1.f;
    go = S.at(t, E.phase) == Light::Green && S.greenLeft(t, E.phase) > need;
    if (!go && p.jay) {  // a few cross against the light, when nothing is close
      Vec2 mid = (city.walkV[E.a].p + city.walkV[E.b].p) * 0.5f;
      go = true;
      for (auto& a : views)
        if (dist2(a.p, mid) < 20.f * 20.f) {
          go = false;
          break;
        }
    }
    // Nobody steps out in front of a car that has claimed, or is in, a turn across this crosswalk.
    for (int c : E.conns)
      if (go && (reservation[c] >= 0 || occupied(c, -1))) go = false;
  }
  if (go) {
    p.target = other(p.edge);
    p.walking = true;
  }
}

void World::updateNpc(int i) {
  Npc& n = npcs[i];
  if (!n.live) return;
  Route& R = n.route;
  R.extendRandom(rng, n.s + 150);
  double sF = n.s + HL;
  float gap, vLead;
  int kLead;
  bool lead = findLeader(i, R, n.s, sF, gap, vLead, kLead);
  const Caution& C = caution;
  float v0 = cornerSpeed(R, n.s, n.v0 * C.vScale *
      (city.lanes[R.lanes[R.indexAt(n.s)]].express ? 1.65f : 1.f));
  float acc = idm(n.v, v0, gap, lead ? n.v - vLead : 0.f, C.a, C.b);
  int kF = R.indexAt(sF);
  const Lane& LF = city.lanes[R.lanes[kF]];
  if (!LF.connector && kF + 1 < (int)R.lanes.size()) {
    float d = float(R.start[kF] + LF.length - sF);
    if (d < 60.f && !(lead && kLead == kF) &&
        !mayEnter(i, R.lanes[kF], R.lanes[kF + 1], d, n.v, n.mem, 6, false, nullptr))
      acc = std::min(acc, idm(n.v, v0, d + 1.5f, n.v, C.a, C.b));  // the stop line as a stopped car
  }
  float pg = pedGap(R, sF, R.at(n.s).p);
  if (pg < 1e8f) acc = std::min(acc, idm(n.v, v0, pg, n.v, C.a, C.b));
  if(i==faultCar && t<brakeUntil) acc=std::min(acc,-6.8f);
  n.v = std::max(0.f, n.v + std::clamp(acc, -C.hard, 2.f) * DT);
  n.s += n.v * DT;
  double front = n.s + HL;
  if (redCrossed(R, n.prevFront, front)) ++npcRedRuns;
  n.prevFront = front;
  n.stillFor = n.v < 0.1f ? n.stillFor + DT : 0.f;
  if (n.stillFor > 90.f) {  // gridlocked somewhere: lift it out rather than jam the city
    respawnNpc(i);
    ++npcRespawns;
  }
}

int World::nextTurn() const {
  const Route& R = ego.route;
  for (int k = R.indexAt(ego.s + spec::FRONT_OFFSET); k < (int)R.lanes.size(); ++k) {
    const Lane& L = city.lanes[R.lanes[k]];
    if (L.connector) return L.turn;
  }
  return STRAIGHT;
}

// ---------------------------------------------------------------- your car's rules driver

Cmd World::rulesCmd(int level) {
  Ego& e = ego;
  const Car& c = e.car;
  const Route& R = e.route;
  Cmd cmd;

  // v1, pure pursuit (Coulter, CMU 1992): steer along the one circle through the rear
  // axle and the route point 6 m ahead that keeps the current heading.
  Sample tgt = R.at(e.s + 6.0);
  float alpha = std::atan2(tgt.p.y - c.y, tgt.p.x - c.x) - c.yaw;
  float Ld = std::max(1.f, dist(tgt.p, carPos(c)));
  cmd.steer = std::atan(2.f * spec::L * std::sin(alpha) / Ld);
  if (level <= 1) {  // v1 also holds 30 mph and knows nothing else
    cmd.accel = std::clamp(0.8f * (SPEED_LIMIT * caution.vScale - c.v), -3.f, 2.f);
    return cmd;
  }

  // v2: slow for bends seen 40 m ahead (2.5 m/s^2 sideways), follow the car in front with IDM.
  double sC = e.s + spec::CENTER_OFFSET, sF = e.s + spec::FRONT_OFFSET;
  const Caution& C = caution;
  float v0 = cornerSpeed(R, e.s, (city.lanes[R.lanes[R.indexAt(e.s)]].express ? 21.f : SPEED_LIMIT) * C.vScale);
  float gap, vLead;
  int kLead;
  bool lead = findLeader(EGO, R, sC, sF, gap, vLead, kLead);
  float acc = idm(c.v, v0, gap, lead ? c.v - vLead : 0.f, C.a, C.b);

  // v3: traffic lights with the dilemma-zone rule, and don't enter a junction someone is
  // crossing. v4: unprotected lefts wait for a 5 s gap. v6: if nobody at the junction has
  // moved for 8 s, go anyway.
  int waitNode = -1;
  if (level >= 3) {
    int kF = R.indexAt(sF);
    const Lane& LF = city.lanes[R.lanes[kF]];
    if (!LF.connector && kF + 1 < (int)R.lanes.size()) {
      float d = float(R.start[kF] + LF.length - sF);
      if (d < 60.f && !(lead && kLead == kF)) {
        bool lightStop = false, brk = level >= 6 && e.junctionStill > 8.f;
        if (!mayEnter(EGO, R.lanes[kF], R.lanes[kF + 1], d, c.v, e.mem, level, brk, &lightStop)) {
          acc = std::min(acc, idm(c.v, v0, d + 1.5f, c.v, C.a, C.b));
          if (!lightStop && c.v < 0.1f && d < 3.f) waitNode = LF.node;
        }
      }
    }
  }
  if (waitNode >= 0 && nobodyMovingAt(waitNode))
    e.junctionStill += DT;
  else
    e.junctionStill = 0;

  // v5: predict every pedestrian 2 s ahead; stop for any that will be in front of the car.
  if (level >= 5) {
    float pg = pedGap(R, sF, carCentre(c));
    if (pg < 1e8f) acc = std::min(acc, idm(c.v, v0, pg, c.v, C.a, C.b));
  }
  if(destination>=0) {
    const float remaining=std::max(0.f,float(destination-e.s));
    const float desired=std::min(remaining*1.2f,std::sqrt(2.7f*remaining));
    acc=std::min(acc,1.75f*(desired-c.v));
  }
  cmd.accel = std::clamp(acc, -8.f, 3.f);
  return cmd;
}

Cmd World::expertCmd() {
  Ego& e = ego;
  std::swap(e.mem, e.oracleMem);
  std::swap(e.junctionStill, e.oracleStill);
  resScratch = reservation;
  Cmd c = rulesCmd(6);
  reservation.swap(resScratch);
  std::swap(e.mem, e.oracleMem);
  std::swap(e.junctionStill, e.oracleStill);
  return c;
}

AheadView World::ahead() const {
  AheadView a;
  const Ego& e = ego;
  const Route& R = e.route;
  double sC = e.s + spec::CENTER_OFFSET, sF = e.s + spec::FRONT_OFFSET;
  float vLead;
  int kLead;
  if (!findLeader(EGO, R, sC, sF, a.lead, vLead, kLead)) a.lead = 1e9f;
  else a.leadSpeed = vLead;
  for (int k = R.indexAt(sF); k < (int)R.lanes.size(); ++k) {
    const Lane& L = city.lanes[R.lanes[k]];
    float d = float(R.start[k] + L.length - sF);
    if (d > 60.f) break;
    if (!L.connector && L.signal >= 0 && d > -2.f) {
      a.line = d;
      a.light = city.lightAt(R.lanes[k], t);
      break;
    }
  }
  a.ped = pedGap(R, sF, carCentre(e.car));
  return a;
}

void World::updateEgo() {
  Ego& e = ego;
  e.route.extendRandom(rng, e.s + 250);
  e.humanDriving = !e.manual && tracker.expertDriving(t);
  bool netDriving = e.external && !e.manual && !e.humanDriving;
  if (netDriving) e.expert = expertCmd();  // before cmd: the label for the moment the network saw
  e.cmd = e.humanDriving ? rulesCmd(6)
          : e.manual     ? e.manualCmd
          : e.external   ? (e.useExpert ? e.expert : e.externalCmd)
                         : rulesCmd(e.rules);
  if (e.humanDriving) e.expert = e.cmd;
  Cmd exec = e.cmd;  // cmd is what the driver wanted; a shove only changes what happens
  exec.steer += e.steerBias;
  if (e.dyn) {
    e.dyn.step(e.car, exec, DT, weather);                      // the dynamic car, 1 ms steps
  } else {
    for (int k = 0; k < 5; ++k) stepCar(e.car, exec, DT / 5);  // physics at 100 Hz
  }
  e.odo += e.car.v * DT;

  float latRear;
  e.s = e.route.project(carPos(e.car), e.s, latRear);
  e.route.project(carCentre(e.car), e.s + spec::CENTER_OFFSET, e.lat);
  double front = e.s + spec::FRONT_OFFSET;
  bool ranRed = redCrossed(e.route, e.prevFront, front);
  e.prevFront = front;

  Vec2 c = carCentre(e.car), f = dirOf(e.car.yaw), r = rightOf(f);
  int hitNpc = -1, hitPed = -1;
  for (int i = 0; i < (int)npcs.size() && hitNpc < 0; ++i) {
    if (!npcs[i].live) continue;
    Sample q = npcPose(i);
    if (dist2(q.p, c) < 36.f && obbOverlap(c, e.car.yaw, q.p, q.heading, HL, HW)) hitNpc = i;
  }
  for (int i = 0; i < (int)peds.size() && hitPed < 0; ++i) {
    Vec2 d = peds[i].pos - c;
    if (std::abs(dot(d, f)) < HL + 0.3f && std::abs(dot(d, r)) < HW + 0.3f) hitPed = i;
  }
  // Physical event counts include the expert cooldown period.
  if(hitNpc>=0 || hitPed>=0) ++impacts;
  if(ranRed) ++redRuns;
  if(!outside && std::abs(e.lat)>1.75f) ++exits;
  outside=std::abs(e.lat)>1.75f;
  int k = tracker.update(t, DT, e.car.v, hitNpc >= 0 || hitPed >= 0, std::abs(e.lat) > 1.75f, ranRed,
                         netDriving ? e.expert.accel : -1e9f);
  if (k == COLLISION) {
    if (hitPed >= 0) {
      tracker.log.back().what = "pedestrian";
    } else {
      float ahead = dot(npcPose(hitNpc).p - c, f);
      tracker.log.back().what = ahead > HL ? "car ahead" : ahead < -HL ? "car behind" : "car beside";
    }
  }
  if (hitNpc >= 0) respawnNpc(hitNpc);  // clear the wreck so nobody stays stuck inside it
  if (hitPed >= 0) respawnPed(peds[hitPed]);
  if (std::abs(e.lat) > 8.f) tow();
}

void World::step() {
  buildViews();
  cleanReservations();
  for (auto& p : peds) updatePed(p);
  for (int i = 0; i < (int)npcs.size(); ++i) updateNpc(i);
  if (hasEgo) updateEgo();
  t += DT;
}

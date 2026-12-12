#include "city.hpp"

Sample Lane::at(float s) const {
  const int n = (int)pts.size() - 1;
  if (s <= 0) {
    Sample a = pts[0];
    a.p = a.p + dirOf(a.heading) * s;
    return a;
  }
  if (s >= length) {
    Sample b = pts[n];
    b.p = b.p + dirOf(b.heading) * (s - length);
    return b;
  }
  float f = s / step;
  int i = std::min((int)f, n - 1);
  float u = f - i;
  const Sample &a = pts[i], &b = pts[i + 1];
  Sample r;
  r.p = a.p + (b.p - a.p) * u;
  r.heading = a.heading + wrapAngle(b.heading - a.heading) * u;
  r.curvature = a.curvature;
  return r;
}

static double cyclePos(double t, float offset, int phase) {
  double c = std::fmod(t + offset, (double)Signal::CYCLE);
  if (phase) c = std::fmod(c + Signal::CYCLE / 2.0, (double)Signal::CYCLE);
  return c;
}

Light Signal::at(double t, int phase) const {
  double c = cyclePos(t, offset, phase);
  return c < GREEN_T ? Light::Green : c < GREEN_T + YELLOW_T ? Light::Yellow : Light::Red;
}

float Signal::greenLeft(double t, int phase) const {
  double c = cyclePos(t, offset, phase);
  return c < GREEN_T ? float(GREEN_T - c) : 0.f;
}

float Signal::timeLeft(double t, int phase) const {
  double c = cyclePos(t, offset, phase);
  if (c < GREEN_T) return float(GREEN_T - c);
  if (c < GREEN_T + YELLOW_T) return float(GREEN_T + YELLOW_T - c);
  return float(CYCLE - c);
}

Light City::lightAt(int lane, double t) const {
  const Lane& L = lanes[lane];
  return L.signal < 0 ? Light::Green : signals[L.signal].at(t, L.phase);
}

static void sampleLine(Lane& L, Vec2 a, Vec2 b) {
  float length = dist(a, b), h = std::atan2(b.y - a.y, b.x - a.x);
  int n = std::max(1, (int)std::ceil(length / 0.5f));
  L.length = length;
  L.step = length / n;
  L.pts.clear();
  for (int i = 0; i <= n; ++i) L.pts.push_back({a + (b - a) * (float(i) / n), h, 0.f});
}

// Quarter circle starting at p0 with heading h0; sign +1 turns left, -1 right.
static void sampleArc(Lane& L, Vec2 p0, float h0, Vec2 centre, float r, float sign) {
  float length = r * PI_F / 2;
  int n = std::max(1, (int)std::ceil(length / 0.5f));
  L.length = length;
  L.step = length / n;
  L.pts.clear();
  for (int i = 0; i <= n; ++i) {
    float a = sign * (L.step * i) / r;
    L.pts.push_back({centre + rotate(p0 - centre, a), wrapAngle(h0 + a), sign / r});
  }
}

// West gate. Two tangential 8 m entry and exit arcs join a 10 m circulating lane.
static float rotaryTrim() { return std::sqrt(18.f*18.f-9.75f*9.75f); }
static void rotaryLane(Lane& l,Vec2 p,float h) {
  const float alpha=std::acos(9.75f/18.f);
  const float turn=l.turn==STRAIGHT?0:l.turn==RIGHT?-1.57079633f:1.57079633f;
  const float enter=8*alpha, circle=10*(2*alpha+turn);
  l.length=2*enter+circle;
  int n=(int)std::ceil(l.length/.36f);
  l.step=l.length/n;
  for(int k=0;k<=n;k++) {
    Sample q{p,h,0};
    float remaining=l.step*k;
    auto arc=[&](float radius,float length) {
      if(remaining<=0 && q.curvature!=0) return;
      float angle=std::min(remaining,length)/radius;
      Vec2 c=q.p-rightOf(dirOf(q.heading))*radius;
      q={c+rotate(q.p-c,angle),wrapAngle(q.heading+angle),1.f/radius};
      remaining-=length;
    };
    arc(-8,enter);arc(10,circle);arc(-8,enter);
    l.pts.push_back(q);
  }
}

void City::build(uint64_t seed, bool expanded) {
  metro = expanded;
  const int size = side();
  auto coordinate = [&](int n) {
    if (!metro) return n * BLOCK;
    return n == 0 ? -180.f : n == 5 ? 420.f : (n-1)*BLOCK;
  };
  auto edge = [](int n) {return n==0 || n==5;};
  auto trim = [&](const Node& n) {
    if(metro && n.gx==0 && n.gy==2) return rotaryTrim();
    return metro && edge(n.gx) && edge(n.gy) ? 62.f : STOP;
  };
  Rng rng(seed);
  nodes.clear();
  lanes.clear();
  streetLanes.clear();
  connectors.clear();
  signals.clear();
  buildings.clear();
  walkV.clear();
  walkE.clear();

  for (int gy = 0; gy < size; ++gy)
    for (int gx = 0; gx < size; ++gx) {
      Node n;
      n.p = {coordinate(gx), coordinate(gy)};
      n.gx = gx;
      n.gy = gy;
      n.arm[0] = gx < size - 1;
      n.arm[1] = gy < size - 1;
      n.arm[2] = gx > 0;
      n.arm[3] = gy > 0;
      if (metro) {
        // Four gated access roads connect the downtown grid to a continuous bypass.
        if (!edge(gy)) {
          if (gx==0 && gy!=2) n.arm[0]=false;
          if (gx==1 && gy!=2) n.arm[2]=false;
          if (gx==4 && gy!=3) n.arm[0]=false;
          if (gx==5 && gy!=3) n.arm[2]=false;
        }
        if (!edge(gx)) {
          if (gy==0 && gx!=3) n.arm[1]=false;
          if (gy==1 && gx!=3) n.arm[3]=false;
          if (gy==4 && gx!=2) n.arm[1]=false;
          if (gy==5 && gx!=2) n.arm[3]=false;
        }
      }
      for (bool a : n.arm) n.degree += a;
      nodes.push_back(n);
    }

  // Street lanes: right-hand traffic, one 3.5 m lane each way, stop line 6 m from the centre.
  for (int a = 0; a < (int)nodes.size(); ++a)
    for (int d = 0; d < 4; ++d) {
      if (!nodes[a].arm[d]) continue;
      Vec2 D = dirVec(d), R = rightOf(D);
      int b = nodeAt(nodes[a].gx + (int)D.x, nodes[a].gy + (int)D.y);
      Lane L;
      L.express=metro && (d%2 ? edge(nodes[a].gx) : edge(nodes[a].gy));
      sampleLine(L, nodes[a].p + D * trim(nodes[a]) + R * (LANE_W / 2), nodes[b].p - D * trim(nodes[b]) + R * (LANE_W / 2));
      L.node = b;
      L.dir = d;
      L.phase = d % 2;
      int id = (int)lanes.size();
      lanes.push_back(std::move(L));
      streetLanes.push_back(id);
      nodes[b].inLane[d] = id;
      nodes[a].outLane[d] = id;
    }

  // Signals at every junction with three or more arms; corners are plain bends.
  for (int i = 0; i < (int)nodes.size(); ++i)
    if (nodes[i].degree >= 3) {
      nodes[i].signal = (int)signals.size();
      signals.push_back({i, rng.uniform(0.f, Signal::CYCLE)});
    }
  if(metro) nodes[12].signal=-1; // yield on entry, no light at the roundabout
  for (int id : streetLanes) lanes[id].signal = nodes[lanes[id].node].signal;

  // Connectors through each junction: straight, right (r = 4.25 m), left (r = 7.75 m).
  for (int n = 0; n < (int)nodes.size(); ++n)
    for (int d = 0; d < 4; ++d) {
      int in = nodes[n].inLane[d];
      if (in < 0) continue;
      const int exits[3] = {d, (d + 3) % 4, (d + 1) % 4};
      const Turn turns[3] = {STRAIGHT, RIGHT, LEFT};
      for (int k = 0; k < 3; ++k) {
        int e = exits[k], out = nodes[n].outLane[e];
        if (out < 0) continue;  // no U-turns, no driving off the map
        Lane C;
        C.connector = true;
        C.node = n;
        C.inDir = d;
        C.dir = e;
        C.turn = turns[k];
        C.from = in;
        C.to = out;
        C.express=lanes[in].express && lanes[out].express;
        Vec2 p0 = lanes[in].pts.back().p, R0 = rightOf(dirVec(d));
        float h0 = lanes[in].pts.back().heading;
        if(metro && n==12) { rotaryLane(C,p0,h0); }
        else if (C.turn == STRAIGHT) {
          sampleLine(C, p0, lanes[out].pts.front().p);
        } else if (C.turn == RIGHT) {
          float r = trim(nodes[n]) - LANE_W / 2;
          sampleArc(C, p0, h0, p0 + R0 * r, r, -1.f);
        } else {
          float r = trim(nodes[n]) + LANE_W / 2;
          sampleArc(C, p0, h0, p0 - R0 * r, r, 1.f);
        }
        C.next = {out};
        int id = (int)lanes.size();
        lanes.push_back(std::move(C));
        lanes[in].next.push_back(id);
        connectors.push_back(id);
      }
    }

  // Two connectors conflict when their paths come within a car width (plus margin).
  for (size_t i = 0; i < connectors.size(); ++i)
    for (size_t j = i + 1; j < connectors.size(); ++j) {
      Lane &A = lanes[connectors[i]], &B = lanes[connectors[j]];
      if (A.node != B.node || A.from == B.from) continue;
      float m = 1e9f;
      for (auto& a : A.pts)
        for (auto& b : B.pts) m = std::min(m, dist2(a.p, b.p));
      if (m < 2.6f * 2.6f) {
        A.conflicts.push_back(connectors[j]);
        B.conflicts.push_back(connectors[i]);
      }
    }

  // Buildings: a 3x3 grid of lots on every block.
  static const uint32_t PAL[] = {0xB0643C, 0x8E8B86, 0xCDBA9A, 0x7B5A48, 0x9FA9B3,
                                 0xD9CCB4, 0x6C7A88, 0xA34A3B, 0xC2C5C7};
  auto pick = [&] { return PAL[rng.below(int(sizeof(PAL) / sizeof(PAL[0])))]; };
  for (int gy = 0; gy < N - 1; ++gy)
    for (int gx = 0; gx < N - 1; ++gx) {
      float x0 = gx * BLOCK + LOT_EDGE, y0 = gy * BLOCK + LOT_EDGE, lot = (BLOCK - 2 * LOT_EDGE) / 3;
      for (int ly = 0; ly < 3; ++ly)
        for (int lx = 0; lx < 3; ++lx) {
          Building b;
          b.c = {x0 + lot * (lx + 0.5f), y0 + lot * (ly + 0.5f)};
          b.half = {lot / 2 - rng.uniform(0.4f, 2.5f), lot / 2 - rng.uniform(0.4f, 2.5f)};
          b.h = rng.uniform(8.f, 34.f);
          b.color = pick();
          if (metro) {
            if (gx==0 && gy==2 && lx!=0) continue; // park
            if (gx==1 && gy==1) b.h*=2.1f;           // downtown
            if (gx==2 && gy==0) b.h*=.43f;           // docks
            if (gx==2 && gy==2) b.h*=.52f;           // campus
          }
          buildings.push_back(b);
        }
    }

  if (metro) {
    // Warehouse blocks, detached homes and office towers outside the central grid.
    for (int side=0;side<4;++side) for(int i=0;i<12;i++) {
      float u=-74.f+i*35.f;
      float entry=(side==0||side==3) ? 80.f : 160.f;
      if (std::abs(u-entry)<24) continue;
      float v=side==0||side==2 ? -50.f : 290.f;
      Building b;
      b.c=side<2?Vec2{v,u}:Vec2{u,v};
      b.half={13,13};
      b.h=side==3?rng.uniform(7,16):side==1?rng.uniform(17,40):rng.uniform(6,12);
      b.color=pick();
      buildings.push_back(b);
    }
  } else {
  // An unbroken wall of buildings round the outside. The video's network froze at an
  // edge junction that looked out at empty ground and sky; this city has no such view.
  const float E = extent(), edge = LOT_EDGE, depth = 20;
  auto wall = [&](Vec2 a, Vec2 b, Vec2 outward) {  // inner face runs from a to b
    float length = dist(a, b);
    int n = std::max(1, (int)std::round(length / 20));
    Vec2 t = (b - a) * (1.f / length);
    for (int i = 0; i < n; ++i) {
      float seg = length / n, dep = depth - rng.uniform(0.f, 4.f);
      Building bd;
      bd.c = a + t * (seg * (i + 0.5f)) + outward * (dep / 2);
      Vec2 hAlong = t * (seg / 2), hOut = outward * (dep / 2);
      bd.half = {std::abs(hAlong.x) + std::abs(hOut.x), std::abs(hAlong.y) + std::abs(hOut.y)};
      bd.h = rng.uniform(12.f, 30.f);
      bd.color = pick();
      buildings.push_back(bd);
    }
  };
  wall({-edge - depth, -edge}, {E + edge + depth, -edge}, {0, -1});         // south, spans corners
  wall({-edge - depth, E + edge}, {E + edge + depth, E + edge}, {0, 1});    // north
  wall({-edge, -edge}, {-edge, E + edge}, {-1, 0});                          // west
  wall({E + edge, -edge}, {E + edge, E + edge}, {1, 0});                     // east

  }
  // Pedestrian network: four corners per junction (NE NW SW SE), sidewalks, crosswalks.
  const int qs[4][2] = {{1, 1}, {-1, 1}, {-1, -1}, {1, -1}};
  for (auto& n : nodes)
    for (auto& q : qs) walkV.push_back({n.p + Vec2{q[0] * WALK, q[1] * WALK}, {}});
  auto addEdge = [&](int a, int b, bool cw, int node, int phase) {
    int id = (int)walkE.size();
    walkE.push_back({a, b, cw, node, phase, {}});
    walkV[a].edges.push_back(id);
    walkV[b].edges.push_back(id);
  };
  const int side[4][2] = {{0, 3}, {0, 1}, {1, 2}, {2, 3}};  // corners either side of arm E, N, W, S
  for (int i = 0; i < (int)nodes.size(); ++i)
    for (int d = 0; d < 4; ++d) {
      if(metro && (edge(nodes[i].gx)||edge(nodes[i].gy))) continue;
      int a = i * 4 + side[d][0], b = i * 4 + side[d][1];
      if (!nodes[i].arm[d]) addEdge(a, b, false, i, 0);  // no road on this side: walk round
      else if (nodes[i].signal >= 0)  // crossing an east-west arm is safe while north-south is green
        addEdge(a, b, true, i, d % 2 ? 0 : 1);
    }
  for (int i = 0; i < (int)nodes.size(); ++i) {
    if(metro && (edge(nodes[i].gx)||edge(nodes[i].gy))) continue;
    if (nodes[i].arm[0] && (!metro || nodes[i].gx<4)) {
      int j = i + 1;
      addEdge(i * 4 + 0, j * 4 + 1, false, -1, 0);
      addEdge(i * 4 + 3, j * 4 + 2, false, -1, 0);
    }
    if (nodes[i].arm[1] && (!metro || nodes[i].gy<4)) {
      int j = i + size;
      addEdge(i * 4 + 0, j * 4 + 3, false, -1, 0);
      addEdge(i * 4 + 1, j * 4 + 2, false, -1, 0);
    }
  }

  // Which crosswalks each connector drives over: turning cars and walkers take turns there.
  auto segDist2 = [](Vec2 p, Vec2 a, Vec2 b) {
    Vec2 ab = b - a;
    float u = std::clamp(dot(p - a, ab) / dot(ab, ab), 0.f, 1.f);
    return dist2(p, a + ab * u);
  };
  for (int e = 0; e < (int)walkE.size(); ++e) {
    WalkEdge& W = walkE[e];
    if (!W.crosswalk) continue;
    for (int id : connectors) {
      Lane& C = lanes[id];
      if (C.node != W.node) continue;
      float m = 1e9f;
      for (auto& s : C.pts) m = std::min(m, segDist2(s.p, walkV[W.a].p, walkV[W.b].p));
      if (m < 1.9f * 1.9f) {
        C.crosswalks.push_back(e);
        W.conns.push_back(id);
      }
    }
  }
}

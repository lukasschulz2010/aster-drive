#include "course.hpp"
#include <algorithm>
#include <cmath>
#include <cstring>
#include "terrain.hpp"

namespace {

constexpr double G = 9.80665;

// ---- natural ground: value noise summed over octaves (fBm)
uint64_t mix(uint64_t z) {
  z += 0x9E3779B97F4A7C15ull;
  z = (z ^ (z >> 30)) * 0xBF58476D1CE4E5B9ull;
  z = (z ^ (z >> 27)) * 0x94D049BB133111EBull;
  return z ^ (z >> 31);
}
double lattice(int64_t ix, int64_t iy, uint64_t seed) {
  uint64_t h = mix(seed ^ mix(uint64_t(ix) * 0x632BE59BD9B4E019ull ^ mix(uint64_t(iy) + 0x1234567ull)));
  return double(h >> 11) * (2.0 / 9007199254740992.0) - 1.0;  // -1..1
}
double noise(double x, double y, uint64_t seed) {
  double fx = std::floor(x), fy = std::floor(y);
  int64_t ix = (int64_t)fx, iy = (int64_t)fy;
  double tx = x - fx, ty = y - fy;
  tx = tx * tx * tx * (tx * (tx * 6 - 15) + 10), ty = ty * ty * ty * (ty * (ty * 6 - 15) + 10);  // quintic: smooth slopes
  double a = lattice(ix, iy, seed), b = lattice(ix + 1, iy, seed), c = lattice(ix, iy + 1, seed), d = lattice(ix + 1, iy + 1, seed);
  return (a + (b - a) * tx) + ((c + (d - c) * tx) - (a + (b - a) * tx)) * ty;
}
double fbm(double x, double y, uint64_t seed, int octaves) {
  double sum = 0, amp = 0.55, f = 1;
  for (int o = 0; o < octaves; ++o, amp *= 0.5, f *= 2.03) sum += amp * noise(x * f, y * f, seed + o * 1013);
  return sum;
}

// ---- what each kind of road is like. Lengths in m, grades and banks as rise over run.
struct KindRules {
  float rMin, rMax, straightMin, straightMax, transition;
  float gradeMax, bankMax, limit, laneW, shoulder, median;
  int lanes;
  float hillAmp, hillWave, smooth, verticalCurve;
  // expected count per 3 km
  float bridges, tunnels, works, damage, unmarked, unpaved, ramps;
  int surface;
  float trees;  // per 100 m of road, each side
};

const KindRules& rulesOf(CourseKind k) {
  using namespace dyn;
  static const KindRules R[COURSE_KINDS] = {
      // highway: 65 mph, two lanes each way, a grass median, long curves
      {700, 2500, 400, 1500, 200, 0.04f, 0.06f, 29.0f, 3.7f, 3.0f, 4.0f, 2, 25, 900, 500, 200,
       1.0f, 0.6f, 0.8f, 0.3f, 0, 0, 2, ASPHALT, 0.3f},
      // urban: 25 mph, tight corners, sidewalks
      {12, 25, 60, 220, 8, 0.06f, 0.0f, 11.2f, 3.3f, 1.5f, 0, 1, 6, 300, 60, 30,
       0.3f, 0.3f, 1.0f, 1.2f, 0.6f, 0, 0, ASPHALT, 0.4f},
      // suburban: 35 mph
      {40, 200, 80, 350, 25, 0.08f, 0.03f, 15.6f, 3.4f, 1.0f, 0, 1, 12, 400, 120, 50,
       0.3f, 0, 0.7f, 0.8f, 0.6f, 0, 0, ASPHALT, 0.8f},
      // rural: 55 mph, narrow shoulders, stretches of gravel
      {120, 600, 150, 800, 60, 0.08f, 0.06f, 24.6f, 3.3f, 1.2f, 0, 1, 35, 600, 200, 80,
       0.8f, 0.2f, 0.5f, 1.0f, 0.8f, 0.8f, 0, ASPHALT, 1.0f},
      // mountain: 45 mph, hairpins, steep, banked
      {30, 160, 40, 250, 25, 0.10f, 0.08f, 20.0f, 3.1f, 0.6f, 0, 1, 120, 700, 150, 60,
       1.2f, 1.0f, 0.5f, 0.8f, 0.5f, 0, 0, ASPHALT, 0.8f},
      // off-road: a trail 3.6 m wide, up to 35% grades, fords instead of bridges
      {12, 60, 20, 120, 10, 0.35f, 0.0f, 12.0f, 3.6f, 0.8f, 0, 0, 30, 220, 20, 8,
       2.5f, 0, 0, 0, 3, 3, 0, DIRT, 2.0f},
  };
  return R[(int)k];
}

float poissonish(float perThreeKm, float length, Rng& rng) {
  return std::floor(perThreeKm * length / 3000.f + rng.uniform());
}

// Moving average over a window of `w` samples, ends held.
void smoothInPlace(std::vector<double>& v, int w) {
  if (w < 2 || v.size() < 3) return;
  std::vector<double> sum(v.size() + 1, 0);
  for (size_t i = 0; i < v.size(); ++i) sum[i + 1] = sum[i] + v[i];
  std::vector<double> out(v.size());
  for (int i = 0; i < (int)v.size(); ++i) {
    int a = std::max(0, i - w / 2), b = std::min((int)v.size(), i + w / 2 + 1);
    out[i] = (sum[b] - sum[a]) / (b - a);
  }
  v = out;
}

// No step between neighbours steeper than g[i] (per sample).
void gradeClamp(std::vector<double>& z, const std::vector<double>& g) {
  for (size_t i = 1; i < z.size(); ++i) z[i] = std::clamp(z[i], z[i - 1] - g[i], z[i - 1] + g[i]);
  for (size_t i = z.size() - 1; i-- > 0;) z[i] = std::clamp(z[i], z[i + 1] - g[i + 1], z[i + 1] + g[i + 1]);
}

enum FeatureKind { VALLEY = 0, RIDGE = 1 };

}  // namespace

const char* courseKindName(CourseKind k) {
  static const char* n[COURSE_KINDS] = {"highway", "urban", "suburban", "rural", "mountain", "offroad"};
  return n[(int)k];
}

bool courseKindByName(const std::string& name, CourseKind& out) {
  for (int i = 0; i < COURSE_KINDS; ++i)
    if (name == courseKindName(CourseKind(i))) return out = CourseKind(i), true;
  if (name == "off-road") return out = CourseKind::Offroad, true;
  return false;
}

const char* surfaceName(int s) {
  static const char* n[] = {"asphalt", "concrete", "gravel", "dirt", "grass", "rock", "mud", "sand", "packed snow", "deep snow", "ice"};
  return s >= 0 && s < dyn::SURFACES ? n[s] : "?";
}

uint32_t surfaceColour(int s) {
  static const uint32_t c[] = {0x3A3C40, 0x8E8C86, 0x9A8F7E, 0x7A5E3E, 0x6F8F4A, 0x7D7B76,
                               0x5A4630, 0xD8C690, 0xE6E9EC, 0xF2F4F6, 0xBFD3E0};
  return s >= 0 && s < dyn::SURFACES ? c[s] : 0xFF00FF;
}

// --------------------------------------------------------------------------- the ground

double Course::natural(double x, double y) const {
  const uint64_t sd = spec.seed * 31 + 7;
  double h = hillAmp * fbm(x / hillWave, y / hillWave, sd, 5);
  for (const Feature& f : features) {
    const CoursePoint& c = pts[std::clamp((int)std::lround(f.s / STEP), 0, (int)pts.size() - 1)];
    double dx = x - c.x, dy = y - c.y, ch = std::cos(c.heading), sh = std::sin(c.heading);
    double u = dx * ch + dy * sh, v = -dx * sh + dy * ch;  // along the road there, and across it
    // A valley (or ridge) running across the road, fading out 4 widths either side of it.
    double across = std::exp(-v * v / (2 * (2 * f.size + 60) * (2 * f.size + 60)));
    double shape = std::exp(-u * u / (2 * f.size * f.size)) * across;
    h += (f.kind == VALLEY ? -f.depth : f.depth) * shape;
  }
  return h;
}

// Rings of cells outward from the query's, until everything not yet looked at is further away
// than the best found (or than `reach`). Ties go to the lowest index, as a scan in order would.
bool Course::nearest(float x, float y, int& index, float& lateral, float reach) const {
  if (pts.empty() || gw == 0) return false;
  const int cx = (int)std::floor((x - gx0) / CELL), cy = (int)std::floor((y - gy0) / CELL);
  if (cx < 0 || cy < 0 || cx >= gw || cy >= gh) return false;  // over 80 m from every sample
  float best = reach * reach;
  index = -1;
  auto visit = [&](int gx, int gy) {
    if (gx < 0 || gy < 0 || gx >= gw || gy >= gh) return;
    const int c = gy * gw + gx;
    for (int k = cellStart[c]; k < cellStart[c + 1]; ++k) {
      const int i = cellPts[k];
      float dx = x - pts[i].x, dy = y - pts[i].y, d2 = dx * dx + dy * dy;
      if (d2 < best || (d2 == best && i < index)) best = d2, index = i;
    }
  };
  for (int r = 0; r <= gw + gh; ++r) {
    if (r == 0) visit(cx, cy);
    for (int gx = cx - r; r > 0 && gx <= cx + r; ++gx) visit(gx, cy - r), visit(gx, cy + r);
    for (int gy = cy - r + 1; gy < cy + r; ++gy) visit(cx - r, gy), visit(cx + r, gy);
    const float bound = r * CELL - 0.5f;  // nearest any unseen sample can be (0.5 m for rounding)
    if (bound > 0 && (bound * bound > best || bound >= reach)) break;
  }
  if (index < 0) return false;
  const CoursePoint& p = pts[index];
  lateral = -(x - p.x) * std::sin(p.heading) + (y - p.y) * std::cos(p.heading);
  return true;
}

CoursePoint Course::at(float s) const {
  if (pts.empty()) return {};
  float f = std::clamp(s / STEP, 0.f, float(pts.size() - 1));
  int i = std::min((int)f, (int)pts.size() - 2);
  float t = f - i;
  CoursePoint a = pts[i];
  const CoursePoint& b = pts[i + 1];
  auto lerp = [t](float p, float q) { return p + (q - p) * t; };
  a.x = lerp(a.x, b.x), a.y = lerp(a.y, b.y), a.z = lerp(a.z, b.z), a.s = lerp(a.s, b.s);
  a.heading = a.heading + wrapAngle(b.heading - a.heading) * t;
  a.curvature = lerp(a.curvature, b.curvature), a.grade = lerp(a.grade, b.grade), a.cross = lerp(a.cross, b.cross);
  a.edgeL = lerp(a.edgeL, b.edgeL), a.edgeR = lerp(a.edgeR, b.edgeR), a.egoLane = lerp(a.egoLane, b.egoLane);
  return a;
}

namespace {
// Where (x, y) is relative to the road: nearest sample, offset along it and across it.
struct Where {
  bool near = false;
  int i = 0;
  double along = 0, lat = 0, beyond = 0;  // beyond: m outside the formation (paved + shoulder); <= 0 on it
  double road = 0;                        // the road surface's plane, extended to here
};

Where locate(const Course& c, double x, double y) {
  Where w;
  int i;
  float lat;
  if (!c.nearest((float)x, (float)y, i, lat)) return w;
  const CoursePoint& p = c.pts[i];
  double ch = std::cos(p.heading), sh = std::sin(p.heading), dx = x - p.x, dy = y - p.y;
  w.near = true, w.i = i;
  w.along = dx * ch + dy * sh, w.lat = -dx * sh + dy * ch;
  w.road = p.z + p.grade * w.along + p.cross * w.lat;
  double outL = p.edgeL + p.shoulder, outR = p.edgeR - p.shoulder;
  w.beyond = w.lat >= 0 ? w.lat - outL : outR - w.lat;
  return w;
}

// The bodies of height() and surface(), given where (x, y) is relative to the road, so
// ground() can look that up once for both.
double heightWith(const Course& c, const Where& w, double x, double y) {
  const CourseSpec& spec = c.spec;
  double n = c.natural(x, y);
  if (!w.near) return n;
  const CoursePoint& p = c.pts[w.i];
  if ((p.zone & Z_TUNNEL) && w.beyond <= 2.0) return w.road;  // the tunnel floor, wall to wall
  if (w.beyond <= 0) {
    double h = w.road;
    if (p.rough > 0) {  // bumps: rock steps, rough patches, uneven ground
      double wave = spec.kind == CourseKind::Offroad ? 2.5 : 1.5;
      h += p.rough * noise(x / wave, y / wave, spec.seed * 131 + 3);
    }
    for (const Pothole& o : c.holes) {
      double d2 = (x - o.p.x) * (x - o.p.x) + (y - o.p.y) * (y - o.p.y);
      if (d2 < o.r * o.r) h -= o.depth * (1 - d2 / (o.r * o.r));  // a bowl
    }
    return h;
  }
  if (p.zone & Z_BRIDGE) return n;  // off the edge of the deck
  // Embankment or cutting: from the formation's edge toward the natural ground at 1 in 2
  // (a trail's at 1 in 1), meeting it where they cross.
  double edge = w.road - p.cross * (w.lat >= 0 ? w.beyond : -w.beyond);
  double k = spec.kind == CourseKind::Offroad ? 1.0 : 0.5;
  return edge + std::clamp(n - edge, -k * w.beyond, k * w.beyond);
}

int surfaceWith(const Course& c, const Where& w, double x, double y) {
  using namespace dyn;
  const CourseSpec& spec = c.spec;
  const bool off = spec.kind == CourseKind::Offroad;
  auto wild = [&] {  // the ground away from the road
    if (!off) return (int)GRASS;
    double v = noise(x / 40, y / 40, spec.seed * 17 + 5);
    double slope = std::abs(c.natural(x + 1, y) - c.natural(x - 1, y)) + std::abs(c.natural(x, y + 1) - c.natural(x, y - 1));
    if (slope > 1.2) return (int)ROCK;  // steeper than about 1 in 1.7
    return v > 0.25 ? (int)DIRT : (int)GRASS;
  };
  if (!w.near) return wild();
  const CoursePoint& p = c.pts[w.i];
  if (w.beyond > 0) return (p.zone & Z_TUNNEL) && w.beyond <= 2.0 ? (int)CONCRETE : wild();
  const double a = std::abs(w.lat);
  if (p.median > 0 && a < p.median) return GRASS;
  if (w.lat > p.edgeL || w.lat < p.edgeR) {  // the shoulder
    if (spec.kind == CourseKind::Highway) return ASPHALT;
    if (spec.kind == CourseKind::Urban) return CONCRETE;
    if (off) return p.surface == SAND || p.surface == SNOW_DEEP || p.surface == MUD ? p.surface : (int)GRASS;
    return GRAVEL;
  }
  if (p.zone & Z_BRIDGE) return CONCRETE;
  return p.surface;
}

double waterWith(const Course& c, const Where& w, double x, double y) {
  double depth = 0;
  for (const Water& o : c.water) {
    double d2 = (x - o.p.x) * (x - o.p.x) + (y - o.p.y) * (y - o.p.y);
    if (d2 < o.r * o.r) depth = std::max(depth, o.level - heightWith(c, w, x, y));
  }
  return depth;
}
}  // namespace

double Course::height(double x, double y) const { return heightWith(*this, locate(*this, x, y), x, y); }
int Course::surface(double x, double y) const { return surfaceWith(*this, locate(*this, x, y), x, y); }
double Course::waterDepth(double x, double y) const { return waterWith(*this, locate(*this, x, y), x, y); }

// --------------------------------------------------------------------------- generation

void Course::build(const CourseSpec& sp) {
  spec = sp;
  const KindRules& K = rulesOf(sp.kind);
  hillAmp = K.hillAmp, hillWave = K.hillWave;
  const bool off = sp.kind == CourseKind::Offroad;
  const int runout = 150;  // m past the end, so nothing ends under the car
  const int N = int((sp.length + runout) / STEP) + 1;

  for (attempts = 0;; ++attempts) {
    Rng rng(sp.seed * 1000003ull + attempts * 7919ull + (uint64_t)sp.kind * 104729ull);
    // ---- curvature along s: straights, and bends entered and left on clothoids
    std::vector<double> k;
    k.reserve(N + 4000);
    double heading = 0;
    auto push = [&](double kappa) { k.push_back(kappa), heading += kappa * STEP; };
    for (int i = 0; i < 60; ++i) push(0);  // start straight
    while ((int)k.size() < N) {
      int straight = (int)rng.uniform(K.straightMin, K.straightMax);
      for (int i = 0; i < straight; ++i) push(0);
      double R = K.rMin * std::pow(K.rMax / K.rMin, rng.uniform()), A;
      if (sp.kind == CourseKind::Urban) A = rng.uniform(80, 100) * PI_F / 180;
      else if (sp.kind == CourseKind::Mountain && rng.uniform() < 0.25) R = rng.uniform(14, 20), A = rng.uniform(150, 178) * PI_F / 180;
      else A = rng.uniform(15, off ? 120 : 90) * PI_F / 180;
      double sign = rng.sign();
      // Keep the course heading east-ish so it does not wander back over itself.
      const double lim = 110 * PI_F / 180;
      if (std::abs(heading + sign * A) > lim) sign = -sign;
      if (std::abs(heading + sign * A) > lim) A = std::max(0.2, lim - std::abs(heading));
      double T = std::min<double>(K.transition, A * R), arc = std::max(0.0, A * R - T);
      int nT = std::max(1, (int)std::lround(T / STEP)), nA = (int)std::lround(arc / STEP);
      for (int i = 0; i < nT; ++i) push(sign / R * (i + 0.5) / nT);
      for (int i = 0; i < nA; ++i) push(sign / R);
      for (int i = 0; i < nT; ++i) push(sign / R * (nT - i - 0.5) / nT);
    }
    k.resize(N);
    pts.assign(N, CoursePoint{});
    double x = 0, y = 0, h = 0;
    for (int i = 0; i < N; ++i) {
      CoursePoint& p = pts[i];
      p.s = i * STEP, p.x = (float)x, p.y = (float)y, p.heading = (float)h, p.curvature = (float)k[i];
      double hm = h + k[i] * STEP / 2;  // midpoint rule
      x += std::cos(hm) * STEP, y += std::sin(hm) * STEP, h += k[i] * STEP;
    }
    // ---- cross-section
    for (CoursePoint& p : pts) {
      p.laneW = K.laneW, p.lanes = K.lanes, p.shoulder = K.shoulder, p.median = K.median, p.surface = K.surface;
      p.limit = K.limit;
      if (K.lanes == 0) p.edgeL = K.laneW / 2, p.edgeR = -K.laneW / 2, p.egoLane = 0;
      else p.edgeL = K.median + K.lanes * K.laneW, p.edgeR = -p.edgeL, p.egoLane = -(K.median + (K.lanes - 0.5f) * K.laneW);
      if (off) p.zone |= Z_UNMARKED | Z_UNPAVED;
    }
    // ---- does it cross itself? (anything far apart along the road must be far apart on the map)
    const float width = pts[0].edgeL + pts[0].shoulder, sep = 2 * width + 14;
    bool crosses = false;
    for (int i = 0; i < N && !crosses; i += 3)
      for (int j = i + int(4 * sep / STEP) + 60; j < N; j += 3) {
        float dx = pts[i].x - pts[j].x, dy = pts[i].y - pts[j].y;
        if (dx * dx + dy * dy < sep * sep) { crosses = true; break; }
      }
    if (crosses && attempts < 200) continue;

    // ---- spatial index for nearest(): each sample in its own 5 m cell
    float x0 = 1e9f, y0 = 1e9f, x1 = -1e9f, y1 = -1e9f;
    for (auto& p : pts) x0 = std::min(x0, p.x), y0 = std::min(y0, p.y), x1 = std::max(x1, p.x), y1 = std::max(y1, p.y);
    gx0 = x0 - 80, gy0 = y0 - 80;
    gw = int((x1 - x0 + 160) / CELL) + 1, gh = int((y1 - y0 + 160) / CELL) + 1;
    cellStart.assign(size_t(gw) * gh + 1, 0);
    std::vector<int> cellOf(N);
    for (int i = 0; i < N; ++i) {
      cellOf[i] = int((pts[i].y - gy0) / CELL) * gw + int((pts[i].x - gx0) / CELL);
      ++cellStart[cellOf[i] + 1];
    }
    for (size_t c = 1; c < cellStart.size(); ++c) cellStart[c] += cellStart[c - 1];
    cellPts.assign(N, 0);
    std::vector<int> fill(cellStart.begin(), cellStart.end() - 1);
    for (int i = 0; i < N; ++i) cellPts[fill[cellOf[i]]++] = i;

    // ---- sections, placed without overlapping each other
    struct Span { float a, b; };
    std::vector<Span> taken;
    auto place = [&](float lenMin, float lenMax, float& a, float& b) {
      for (int tries = 0; tries < 40; ++tries) {
        float L = rng.uniform(lenMin, lenMax);
        a = rng.uniform(180, std::max(181.f, sp.length - L - 120)), b = a + L;
        bool clash = false;
        for (Span t : taken) clash = clash || (a < t.b + 60 && b > t.a - 60);
        if (!clash) return taken.push_back({a, b}), true;
      }
      return false;
    };
    auto mark = [&](float a, float b, uint8_t z) {
      for (int i = std::max(0, int(a / STEP)); i <= std::min(N - 1, int(b / STEP)); ++i) pts[i].zone |= z;
    };
    features.clear();
    float a, b;
    for (int n = (int)poissonish(K.bridges, sp.length, rng); n-- > 0;)
      if (place(off ? 40 : 70, off ? 60 : 180, a, b))
        features.push_back({VALLEY, (a + b) / 2, (b - a) / 3, off ? rng.uniform(2.0f, 3.5f) : rng.uniform(14, 30)});
    for (int n = (int)poissonish(K.tunnels, sp.length, rng); n-- > 0;)
      if (place(140, 380, a, b)) {
        const bool big = sp.kind == CourseKind::Highway || sp.kind == CourseKind::Mountain || sp.kind == CourseKind::Rural;
        features.push_back({RIDGE, (a + b) / 2, (b - a) / 2.6f, big ? rng.uniform(35, 60) : rng.uniform(20, 28)});
      }
    std::vector<Span> works, damaged, unmarked, unpaved, ramps;
    for (int n = (int)poissonish(K.works, sp.length, rng); n-- > 0;)
      if (place(sp.kind == CourseKind::Highway ? 450 : 150, sp.kind == CourseKind::Highway ? 700 : 350, a, b)) works.push_back({a, b});
    for (int n = (int)poissonish(K.ramps, sp.length, rng); n-- > 0;)
      if (place(330, 330, a, b)) ramps.push_back({a, b});
    for (int n = (int)poissonish(K.damage, sp.length, rng); n-- > 0;)
      if (place(80, 250, a, b)) damaged.push_back({a, b});
    if (!off) {
      for (int n = (int)poissonish(K.unpaved, sp.length, rng); n-- > 0;)
        if (place(300, 700, a, b)) unpaved.push_back({a, b});
      for (int n = (int)poissonish(K.unmarked, sp.length, rng); n-- > 0;) {  // may overlap others
        float L = rng.uniform(200, 600), s0 = rng.uniform(150, std::max(151.f, sp.length - L));
        unmarked.push_back({s0, s0 + L});
      }
    }

    // ---- off-road: sections of different ground, and how rough each is. Soft or slippery
    // ground is kept to gentler climbs: the steepest grade each can be climbed at by a
    // four-wheel-drive car with all-terrain tyres, dry, with some margin (mud and deep
    // snow 12%, sand 15%, grass 18%, firm dirt and gravel 30%, rock 35%).
    std::vector<double> gmax(N, K.gradeMax * STEP);
    if (off) {
      using namespace dyn;
      const int kinds[] = {DIRT, GRAVEL, GRASS, MUD, SAND, ROCK, SNOW_DEEP, DIRT};
      const float rough[] = {0.03f, 0.03f, 0.05f, 0.02f, 0.03f, 0.10f, 0.02f, 0.03f};
      const float climb[] = {0.30f, 0.30f, 0.18f, 0.12f, 0.15f, 0.35f, 0.12f, 0.30f};
      int i = 0, k0 = 0;
      while (i < N) {
        int L = int(rng.uniform(70, 200) / STEP), pick = i < 150 ? 0 : rng.below(8);
        if (pick == k0 && pick != 0) pick = 0;  // no two of the same in a row
        for (int j = i; j < std::min(N, i + L); ++j) pts[j].surface = kinds[pick], pts[j].rough = rough[pick];
        // the limit reaches 15 m either side, so a climb doesn't start just before the mud
        for (int j = std::max(0, i - 15); j < std::min(N, i + L + 15); ++j) gmax[j] = std::min<double>(gmax[j], climb[pick] * STEP);
        k0 = pick, i += L;
      }
      for (const Feature& f : features)  // down to a ford and out of it: 18% at most
        for (int j = std::max(0, int((f.s - 3 * f.size) / STEP)); j <= std::min(N - 1, int((f.s + 3 * f.size) / STEP)); ++j)
          gmax[j] = std::min<double>(gmax[j], 0.18 * STEP);
    }

    // ---- height: a profile designed over the natural ground, grade-limited, with vertical curves.
    // Roads are designed over the ground before valleys and ridges are cut, so they bridge
    // and tunnel; a trail follows the ground as it is, down into the ford and out.
    std::vector<Feature> keep = features;
    if (!off) features.clear();
    std::vector<double> z(N);
    for (int i = 0; i < N; ++i) z[i] = natural(pts[i].x, pts[i].y);
    features = keep;
    smoothInPlace(z, int(K.smooth / STEP));
    gradeClamp(z, gmax);
    smoothInPlace(z, int(K.verticalCurve / STEP));
    gradeClamp(z, gmax);
    for (int i = 0; i < N; ++i) pts[i].z = (float)z[i];
    for (int i = 0; i < N; ++i) {
      int a0 = std::max(0, i - 1), b0 = std::min(N - 1, i + 1);
      pts[i].grade = float((z[b0] - z[a0]) / ((b0 - a0) * STEP));
    }
    // bridges and tunnels are wherever the road ends up far above or below the ground
    if (!off) {
      std::vector<uint8_t> flag(N, 0);
      for (int i = 0; i < N; ++i) {
        double gap = z[i] - natural(pts[i].x, pts[i].y);
        flag[i] = gap > 6 ? Z_BRIDGE : gap < -10 ? Z_TUNNEL : 0;
      }
      for (uint8_t f : {(uint8_t)Z_BRIDGE, (uint8_t)Z_TUNNEL})
        for (int i = 0; i < N; ++i)
          if (flag[i] == f) {
            int j = i;
            while (j + 1 < N && flag[j + 1] == f) ++j;
            int pad = f == Z_BRIDGE ? 6 : 4;
            mark((i - pad) * STEP, (j + pad) * STEP, f);
            i = j;
          }
    }

    // ---- banking into bends. At the limit a bend needs v^2 / (g R) of sideways force; the
    // bank carries 60% of it and tyre friction the rest, up to the kind's maximum bank
    // (AASHTO's method 2 shares it this way); ramped over the transitions by smoothing.
    {
      std::vector<double> e(N);
      for (int i = 0; i < N; ++i) {
        double need = 0.6 * double(K.limit) * K.limit * std::abs(pts[i].curvature) / G;
        e[i] = -(pts[i].curvature > 0 ? 1 : -1) * std::clamp(need, 0.0, (double)K.bankMax);
      }
      smoothInPlace(e, int(K.transition / STEP) | 1);
      for (int i = 0; i < N; ++i) pts[i].cross = (float)e[i];
    }
    if (off)  // a trail lies across the hillside: its cross slope is the ground's, up to 12% (about 7 degrees off camber)
      for (int i = 0; i < N; ++i) {
        CoursePoint& p = pts[i];
        double ls = -std::sin(p.heading), lc = std::cos(p.heading);
        double d = (natural(p.x + 2 * ls, p.y + 2 * lc) - natural(p.x - 2 * ls, p.y - 2 * lc)) / 4;
        p.cross = (float)std::clamp(d, -0.12, 0.12);
      }

    // ---- what each section does to the road
    for (Span u : unmarked) mark(u.a, u.b, Z_UNMARKED);
    for (Span u : unpaved) {
      mark(u.a, u.b, Z_UNPAVED | Z_UNMARKED);
      for (int i = int(u.a); i <= std::min(N - 1, int(u.b)); ++i) pts[i].surface = dyn::GRAVEL, pts[i].limit = std::min(pts[i].limit, 17.f);
    }
    holes.clear(), cones.clear(), trees.clear(), water.clear();
    for (Span d : damaged) {
      mark(d.a, d.b, Z_DAMAGED);
      for (int i = int(d.a); i <= std::min(N - 1, int(d.b)); ++i) pts[i].rough = 0.015f, pts[i].limit *= 0.75f;
      for (int n = int((d.b - d.a) / 10); n-- > 0;) {  // potholes, on your side of the road
        const CoursePoint& p = pts[std::min(N - 1, int(rng.uniform(d.a, d.b)))];
        float lo = p.edgeR + 0.4f, hi = p.lanes == 2 ? -p.median - 0.4f : p.edgeL - 0.4f;
        float lat = rng.uniform(lo, hi);
        holes.push_back({{p.x - lat * std::sin(p.heading), p.y + lat * std::cos(p.heading)}, rng.uniform(0.25f, 0.55f), rng.uniform(0.04f, 0.12f)});
      }
    }
    auto coneAt = [&](float s, float lat) {
      const CoursePoint& p = pts[std::clamp(int(s / STEP), 0, N - 1)];
      cones.push_back({{p.x - lat * std::sin(p.heading), p.y + lat * std::cos(p.heading)}});
    };
    for (Span w : works) {
      mark(w.a, w.b, Z_CONSTRUCTION);
      const CoursePoint& p0 = pts[int(w.a)];
      if (p0.lanes == 2) {
        // The inside lane is closed: a taper of cones from the median across to the lane line
        // over 120 m, then a line of them; traffic in that lane has to merge right.
        float line = -(p0.median + p0.laneW) + 0.35f, start = -p0.median - 0.2f;
        for (float s = w.a; s <= w.b; s += 8) {
          float t = std::clamp((s - w.a) / 120, 0.f, 1.f), back = std::clamp((w.b - s) / 60, 0.f, 1.f);
          coneAt(s, start + (line - start) * std::min(t, back));
        }
        for (int i = int(w.a) - 300; i <= std::min(N - 1, int(w.b)); ++i)
          if (i >= 0) pts[i].limit = std::min(pts[i].limit, i < int(w.a) ? 24.6f : 20.1f);
      } else {
        // Your lane is narrowed by cones 0.45 m in from its edge; you keep 0.5 m to the left.
        for (float s = w.a; s <= w.b; s += 6) {
          float t = std::clamp((s - w.a) / 30, 0.f, 1.f), back = std::clamp((w.b - s) / 30, 0.f, 1.f);
          coneAt(s, p0.edgeR + 0.45f * std::min(t, back));
        }
        for (int i = int(w.a) - 40; i <= std::min(N - 1, int(w.b) + 10); ++i)
          if (i >= 0) {
            float t = std::clamp(std::min(i - (w.a - 40), w.b + 10 - i) / 40.f, 0.f, 1.f);
            pts[i].egoLane += 0.5f * t, pts[i].limit = std::min(pts[i].limit, 0.7f * K.limit);
          }
      }
    }
    for (Span r : ramps) {  // an acceleration lane joining on the right: 270 m, then a 60 m taper
      mark(r.a, r.b, Z_RAMP);
      for (int i = int(r.a); i <= std::min(N - 1, int(r.b)); ++i) {
        float t = std::clamp((r.b - i) / 60.f, 0.f, 1.f), in = std::clamp((i - r.a) / 30.f, 0.f, 1.f);
        pts[i].edgeR -= pts[i].laneW * std::min(t, in);
      }
    }

    if (off) {
      using namespace dyn;
      for (const Feature& f : features) {  // a ford where the trail crosses each stream
        if (f.kind != VALLEY) continue;
        int lo = std::clamp(int((f.s - 3 * f.size) / STEP), 0, N - 1), hi = std::clamp(int((f.s + 3 * f.size) / STEP), 0, N - 1);
        int bottom = lo;
        for (int j = lo; j <= hi; ++j)
          if (pts[j].z < pts[bottom].z) bottom = j;
        // only a real hollow holds water: the trail must climb out of it both ways within the
        // pool's radius, or the water would run on down the trail deeper than the ford
        if (bottom - 12 < lo || bottom + 12 > hi) continue;
        float depth = rng.uniform(0.2f, 0.45f);
        water.push_back({{pts[bottom].x, pts[bottom].y}, 9, pts[bottom].z + depth});
        for (int j = std::max(0, bottom - 15); j <= std::min(N - 1, bottom + 15); ++j) pts[j].surface = GRAVEL, pts[j].rough = 0.04f;
        // a stream bed is level across: the trail's side slope fades out over 10 m into the ford
        for (int j = std::max(0, bottom - 20); j <= std::min(N - 1, bottom + 20); ++j)
          pts[j].cross *= std::clamp((std::abs(j - bottom) - 10) / 10.f, 0.f, 1.f);
      }
    } else {
      for (const Feature& f : features)  // a river under each bridge
        if (f.kind == VALLEY) {
          const CoursePoint& c = pts[std::clamp(int(f.s / STEP), 0, N - 1)];
          water.push_back({{c.x, c.y}, f.size * 1.2f, float(natural(c.x, c.y)) + 1.5f});
        }
    }

    // ---- trees beside the road, never on it
    for (int i = 0; i < N; i += 4) {
      if (rng.uniform() > K.trees * 4 / 100) continue;
      const CoursePoint& p = pts[i];
      if (p.zone & (Z_BRIDGE | Z_TUNNEL)) continue;
      float side = rng.sign(), base = side > 0 ? p.edgeL + p.shoulder : -(p.edgeR - p.shoulder);
      float lat = side * (base + 2.5f + rng.uniform(0, off ? 14.f : 30.f));
      Vec2 q{p.x - lat * std::sin(p.heading), p.y + lat * std::cos(p.heading)};
      int j;
      float l2;
      if (nearest(q.x, q.y, j, l2) && (l2 >= 0 ? l2 - pts[j].edgeL - pts[j].shoulder : pts[j].edgeR - pts[j].shoulder - l2) < 2) continue;
      trees.push_back({q, rng.uniform(0.2f, 0.4f), rng.uniform(6, 14)});
    }
    break;
  }
}

// --------------------------------------------------------------------------- the physics' view

void Course::ground(double x, double y, double& h, double n[3], int& surf, double& wet, uint8_t* zone) const {
  const Where w = locate(*this, x, y);  // once, for the height, surface and water here
  if (zone) *zone = w.near ? pts[w.i].zone : 0;
  surf = surfaceWith(*this, w, x, y);
  wet = water.empty() ? 0 : waterWith(*this, w, x, y);
  const double e = 0.05;
  if (w.near && w.beyond <= 0 && !(pts[w.i].zone & Z_TUNNEL && w.beyond > 0)) {
    // On the road: its plane, plus the slope of any bumps or pothole under this point.
    const CoursePoint& p = pts[w.i];
    double ch = std::cos(p.heading), sh = std::sin(p.heading);
    double gx = p.grade * ch - p.cross * sh, gy = p.grade * sh + p.cross * ch;  // dz/dx, dz/dy of the plane
    h = w.road;
    bool bumpy = p.rough > 0;
    for (const Pothole& o : holes) bumpy = bumpy || (x - o.p.x) * (x - o.p.x) + (y - o.p.y) * (y - o.p.y) < (o.r + e) * (o.r + e);
    if (bumpy) {
      double extra = heightWith(*this, w, x, y) - h;
      gx += (height(x + e, y) - height(x - e, y)) / (2 * e) - gx;
      gy += (height(x, y + e) - height(x, y - e)) / (2 * e) - gy;
      h += extra;
    }
    double m = std::sqrt(gx * gx + gy * gy + 1);
    n[0] = -gx / m, n[1] = -gy / m, n[2] = 1 / m;
    return;
  }
  h = heightWith(*this, w, x, y);
  double dx = (height(x + e, y) - height(x - e, y)) / (2 * e), dy = (height(x, y + e) - height(x, y - e)) / (2 * e);
  double m = std::sqrt(dx * dx + dy * dy + 1);
  n[0] = -dx / m, n[1] = -dy / m, n[2] = 1 / m;
}

namespace {
struct CourseGround : dyn::Terrain {
  const Course* c;
  bool snow, wet;
  CourseGround(const Course* course, bool sn, bool wt) : c(course), snow(sn), wet(wt) {}
  dyn::Ground at(double x, double y) const override {
    dyn::Ground g;
    double n[3];
    uint8_t zone = 0;
    c->ground(x, y, g.h, n, g.surface, g.water, &zone);
    g.n = {n[0], n[1], n[2]};
    if (snow && !(zone & Z_TUNNEL) && g.surface <= dyn::GRASS) g.surface = dyn::SNOW_PACKED;
    if (wet && !(zone & Z_TUNNEL))
      for (const Pothole& o : c->holes) {  // a puddle in each pothole, to its brim
        double d2 = (x - o.p.x) * (x - o.p.x) + (y - o.p.y) * (y - o.p.y);
        if (d2 < o.r * o.r) g.water = std::max(g.water, o.depth * (1 - d2 / (o.r * o.r)));
      }
    return g;
  }
};
}  // namespace

std::shared_ptr<const dyn::Terrain> courseTerrain(const Course& c, bool snow, bool wet) {
  return std::make_shared<CourseGround>(&c, snow, wet);
}

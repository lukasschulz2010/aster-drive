// Drawing a course: the ground, the road and what stands on it. Shared by the course viewer
// and the cameras (the network sees a course exactly as you do in the viewer).
#include "course_render.hpp"
#include <algorithm>
#include <cmath>
#include <string>
#include <vector>
#include "raymath.h"
#include "rlgl.h"

namespace {
constexpr int DIRT_ID = 3, GRASS_ID = 4;  // dyn::DIRT, dyn::GRASS (dyn's headers and raylib both define PI)
constexpr float GRID = 4;   // m between the ground mesh's vertices
constexpr int CHUNK = 48;   // cells along each side of one ground mesh
constexpr float AROUND = 320;  // m of ground drawn either side of the course

Color mix(Color a, Color b, float t) {
  t = std::clamp(t, 0.f, 1.f);
  return Color{(unsigned char)(a.r + (b.r - a.r) * t), (unsigned char)(a.g + (b.g - a.g) * t),
               (unsigned char)(a.b + (b.b - a.b) * t), a.a};
}

// The colour of what lies at a place, as the weather leaves it: darker when wet, glazed when
// frozen, under snow by the weather's `white` (less on roads, which traffic and ploughs clear).
Color weathered(uint32_t rgb, const Weather& wx, bool road, bool covered) {
  Color c = hex(rgb);
  if (covered) return c;
  if (wx.wetness > 0) c = shade(c, 1 - 0.32f * std::min(1.f, wx.wetness));
  if (road && wx.wetness > 0 && wx.tempC <= 0) c = mix(c, hex(0xB9C9D6), 0.35f);
  if (wx.white > 0) c = mix(c, hex(0xEEF2F5), wx.white * (road ? 0.55f : 1.f));
  return c;
}

// Sunlight baked into the colours: the shader does fog, daylight and headlamps but no shading,
// and a hillside lit evenly all over has no shape.
float sunOn(double nx, double ny, double nz) {
  const double lx = -0.45, ly = 0.35, lz = 0.82;  // the sun high in the south-west... of this frame
  return float(0.58 + 0.42 * std::max(0.0, (nx * lx + ny * ly + nz * lz) / std::sqrt(nx * nx + ny * ny + nz * nz)));
}

// Triangles in world space with a colour per vertex, uploaded in pieces.
struct Builder {
  bool upload = true;
  std::vector<float> v;
  std::vector<unsigned char> c;
  std::vector<Mesh> out;
  void tri(Vector3 a, Vector3 b, Vector3 d, Color k) {
    for (Vector3 p : {a, b, d}) v.insert(v.end(), {p.x, p.y, p.z}), c.insert(c.end(), {k.r, k.g, k.b, k.a});
    if (v.size() >= 3 * 24000) flush();  // pieces of road short enough to skip when out of view
  }
  void quad(Vector3 a, Vector3 b, Vector3 d, Vector3 e, Color k) { tri(a, b, d, k), tri(a, d, e, k); }  // a b d e around
  void flush() {
    if (v.empty()) return;
    Mesh m{};
    m.vertexCount = int(v.size() / 3), m.triangleCount = m.vertexCount / 3;
    m.vertices = (float*)MemAlloc(unsigned(v.size() * sizeof(float)));
    m.colors = (unsigned char*)MemAlloc(unsigned(c.size()));
    std::copy(v.begin(), v.end(), m.vertices), std::copy(c.begin(), c.end(), m.colors);
    if (upload) UploadMesh(&m, false);
    out.push_back(m), v.clear(), c.clear();
  }
};

// The ground: chunks of a 4 m grid near the course. Under the road (out to 4 m past its
// shoulders) the mesh is sunk 0.6 m so the road's own finer mesh is what shows; under a
// bridge it is the valley floor.
void buildGround(const Course& c, const Weather& wx, std::vector<Mesh>& out, bool upload) {
  float x0 = 1e9f, y0 = 1e9f, x1 = -1e9f, y1 = -1e9f;
  for (const CoursePoint& p : c.pts) x0 = std::min(x0, p.x), y0 = std::min(y0, p.y), x1 = std::max(x1, p.x), y1 = std::max(y1, p.y);
  x0 -= AROUND, y0 -= AROUND, x1 += AROUND, y1 += AROUND;
  auto heightAt = [&](double x, double y, bool& raised) {
    int i;
    float l;
    raised = false;
    if (c.nearest((float)x, (float)y, i, l, 40)) {
      const CoursePoint& p = c.pts[i];
      if (p.zone & Z_BRIDGE) return c.natural(x, y);
      // over a tunnel the hill stays clear of the tube (whose slab is 6.6 m up)
      if ((p.zone & Z_TUNNEL) && l < p.edgeL + p.shoulder + 8 && l > p.edgeR - p.shoulder - 8)
        return raised = true, std::max(c.natural(x, y), p.z + 7.2);
      if (l < p.edgeL + p.shoulder + 4 && l > p.edgeR - p.shoulder - 4) return c.height(x, y) - 0.6;
    }
    return c.height(x, y);
  };
  const float span = CHUNK * GRID;
  for (float cy = y0; cy < y1; cy += span)
    for (float cx = x0; cx < x1; cx += span) {
      float best = 1e18f;
      for (size_t i = 0; i < c.pts.size(); i += 10) best = std::min(best, dist2({cx + span / 2, cy + span / 2}, {c.pts[i].x, c.pts[i].y}));
      if (std::sqrt(best) > AROUND + span * 0.71f) continue;
      const int n = CHUNK + 1;
      std::vector<Vector3> pos(n * n);
      std::vector<Color> col(n * n);
      std::vector<char> raised(n * n);
      for (int j = 0; j < n; ++j)
        for (int i = 0; i < n; ++i) {
          double x = cx + i * GRID, y = cy + j * GRID;
          bool up;
          double z = heightAt(x, y, up);
          double nx = c.natural(x - 2, y) - c.natural(x + 2, y), ny = c.natural(x, y - 2) - c.natural(x, y + 2);
          Color k = weathered(surfaceColour(c.surface(x, y)), wx, false, false);
          const int v = j * n + i;
          pos[v] = at3(x, y, z), col[v] = shade(k, sunOn(nx, ny, 4)), raised[v] = up;
        }
      // A triangle with corners both over a tunnel (raised to its roof) and in the cutting in
      // front of it (at road level) would slope across the portal's opening. It gets its own
      // corners, the raised ones dropped to the cutting floor; the step this leaves stands
      // behind the headwall and outside the tube, where nothing sees it.
      std::vector<unsigned short> idx;
      std::vector<Vector3> extraP;
      std::vector<Color> extraC;
      for (int j = 0; j < CHUNK; ++j)
        for (int i = 0; i < CHUNK; ++i) {
          const int a = j * n + i, b = a + 1, d = a + n, e = d + 1;
          // counter-clockwise seen from above in raylib's frame (y up, north is -z)
          const int tris[2][3] = {{a, b, e}, {a, e, d}};
          for (const auto& tri : tris) {
            float lowest = 1e9f, highUp = -1e9f;
            bool anyUp = false;
            for (int q : tri) {
              if (raised[q]) anyUp = true, highUp = std::max(highUp, pos[q].y);
              else lowest = std::min(lowest, pos[q].y);
            }
            if (!anyUp || lowest > highUp - 3) {
              for (int q : tri) idx.push_back((unsigned short)q);
              continue;
            }
            for (int q : tri) {
              Vector3 p = pos[q];
              if (raised[q]) p.y = lowest;
              idx.push_back((unsigned short)(n * n + extraP.size()));
              extraP.push_back(p), extraC.push_back(col[q]);
            }
          }
        }
      Mesh m{};
      m.vertexCount = int(n * n + extraP.size()), m.triangleCount = int(idx.size() / 3);
      m.vertices = (float*)MemAlloc(unsigned(m.vertexCount * 3 * sizeof(float)));
      m.colors = (unsigned char*)MemAlloc(unsigned(m.vertexCount * 4));
      m.indices = (unsigned short*)MemAlloc(unsigned(idx.size() * sizeof(unsigned short)));
      for (int v = 0; v < m.vertexCount; ++v) {
        const Vector3 p = v < n * n ? pos[v] : extraP[v - n * n];
        const Color k = v < n * n ? col[v] : extraC[v - n * n];
        m.vertices[v * 3] = p.x, m.vertices[v * 3 + 1] = p.y, m.vertices[v * 3 + 2] = p.z;
        m.colors[v * 4] = k.r, m.colors[v * 4 + 1] = k.g, m.colors[v * 4 + 2] = k.b, m.colors[v * 4 + 3] = 255;
      }
      std::copy(idx.begin(), idx.end(), m.indices);
      if (upload) UploadMesh(&m, false);
      out.push_back(m);
    }
}

// The road: cross-sections every 2 m, in bands (verge, shoulder, carriageway, median), each
// coloured by what Course::surface says is there; then lane lines, bridge sides and piers,
// tunnel walls, ceiling and lamps.
void buildRoad(const Course& c, const Weather& wx, std::vector<Mesh>& out, bool upload) {
  Builder B;
  B.upload = upload;
  const int N = (int)c.pts.size();
  const bool off = c.spec.kind == CourseKind::Offroad;
  auto point = [&](const CoursePoint& p, float l, float lift) {
    double x = p.x - l * std::sin(p.heading), y = p.y + l * std::cos(p.heading);
    double z = p.zone & Z_BRIDGE ? p.z + p.cross * l : c.height(x, y);
    return at3(x, y, z + lift);
  };
  auto mid = [&](const CoursePoint& p, float l) {
    return Vec2{p.x - l * std::sin(p.heading), p.y + l * std::cos(p.heading)};
  };
  for (int i = 0; i + 2 < N; i += 2) {
    const CoursePoint &p = c.pts[i], &q = c.pts[i + 2];
    const bool covered = (p.zone & Z_TUNNEL) && (q.zone & Z_TUNNEL), bridge = (p.zone & Z_BRIDGE) && (q.zone & Z_BRIDGE);
    // the band edges, right to left
    std::vector<float> e;
    auto edges = [&](const CoursePoint& r) {
      std::vector<float> o;
      if (!bridge && !covered) o.push_back(r.edgeR - r.shoulder - 5);
      if (covered) o.push_back(r.edgeR - r.shoulder - 0.5f);  // a kerb out to the tunnel wall
      o.push_back(r.edgeR - r.shoulder), o.push_back(r.edgeR);
      if (r.median > 0) o.push_back(-r.median), o.push_back(r.median);
      o.push_back(r.edgeL), o.push_back(r.edgeL + r.shoulder);
      if (!bridge && !covered) o.push_back(r.edgeL + r.shoulder + 5);
      if (covered) o.push_back(r.edgeL + r.shoulder + 0.5f);
      return o;
    };
    std::vector<float> ep = edges(p), eq = edges(q);
    if (ep.size() != eq.size()) eq = ep;  // a median starting or ending: keep this strip's bands
    for (size_t k = 0; k + 1 < ep.size(); ++k) {
      float lm = (ep[k] + ep[k + 1]) / 2;
      Vec2 m = mid(p, lm);
      bool carriage = lm > p.edgeR && lm < p.edgeL && !(p.median > 0 && std::abs(lm) < p.median);
      int surf = bridge && carriage ? 1 : c.surface(m.x, m.y);  // concrete deck
      // a trail or an unpaved road whitens under snow like the ground around it
      Color col = weathered(surfaceColour(surf), wx, carriage && !off && !(p.zone & Z_UNPAVED), covered);
      if (p.zone & Z_DAMAGED && carriage) col = shade(col, 0.9f);
      float lift = carriage ? 0.03f : 0.02f;
      B.quad(point(p, ep[k], lift), point(p, ep[k + 1], lift), point(q, eq[k + 1], lift), point(q, eq[k], lift), col);
    }
    // ---- wheel ruts: a trail or an unpaved road is worn into two tracks per lane, which is
    // what shows where it goes across grass, or under snow, where the ground beside it is the
    // same colour. Soil shows through on grass; elsewhere the ruts are packed and darker.
    if ((off || (p.zone & Z_UNPAVED)) && !covered && !bridge) {
      std::vector<float> centres;
      if (p.lanes == 0) centres.push_back(0.f);
      else
        for (int k = 0; k < p.lanes; ++k) centres.push_back(p.laneW * (k + 0.5f) + p.median), centres.push_back(-p.laneW * (k + 0.5f) - p.median);
      for (float lc : centres)
        for (float side : {-0.8f, 0.8f}) {
          const float l0 = lc + side - 0.22f, l1 = lc + side + 0.22f;
          Vec2 m = mid(p, lc + side);
          const int surf = c.surface(m.x, m.y);
          uint32_t base = surfaceColour(surf);
          Color rut = surf == GRASS_ID ? mix(hex(base), hex(surfaceColour(DIRT_ID)), 0.55f) : shade(hex(base), 0.8f);
          rut = weathered((uint32_t(rut.r) << 16) | (uint32_t(rut.g) << 8) | rut.b, wx, true, false);
          if (wx.snowM > 0) rut = shade(rut, 0.8f);
          B.quad(point(p, l0, 0.04f), point(p, l1, 0.04f), point(q, l1, 0.04f), point(q, l0, 0.04f), rut);
        }
    }
    // ---- lane lines (none on unmarked roads, nor on trails)
    if (!off && !(p.zone & Z_UNMARKED) && p.lanes > 0) {
      const Color white = weathered(0xEDEDE6, wx, true, covered), yellow = weathered(0xE8B923, wx, true, covered);
      auto line = [&](float l, float w, Color col, bool dashed) {
        if (dashed && std::fmod(p.s, 12.f) >= 4) return;
        B.quad(point(p, l - w / 2, 0.05f), point(p, l + w / 2, 0.05f), point(q, l + w / 2, 0.05f), point(q, l - w / 2, 0.05f), col);
      };
      line(p.edgeR + 0.15f, 0.15f, white, false);
      line(p.edgeL - 0.15f, 0.15f, white, false);
      if (p.median > 0) {
        line(-p.median - 0.15f, 0.15f, yellow, false), line(p.median + 0.15f, 0.15f, yellow, false);
        for (int k = 1; k < p.lanes; ++k) line(-p.median - k * p.laneW, 0.12f, white, true), line(p.median + k * p.laneW, 0.12f, white, true);
        if (p.zone & Z_RAMP) line(-p.median - p.lanes * p.laneW, 0.15f, white, true);
      } else {
        line(-0.09f, 0.1f, yellow, false), line(0.09f, 0.1f, yellow, false);
      }
    }
    // ---- bridges: the deck's edge, a parapet each side, a pier every 30 m
    if (bridge) {
      const Color concrete = weathered(0x9A9890, wx, false, false), dark = shade(concrete, 0.7f);
      for (int side : {-1, 1}) {
        float l = side > 0 ? p.edgeL + p.shoulder : p.edgeR - p.shoulder, lq = side > 0 ? q.edgeL + q.shoulder : q.edgeR - q.shoulder;
        Vector3 a = point(p, l, 0), b = point(q, lq, 0);
        B.quad(a, b, {b.x, b.y + 0.9f, b.z}, {a.x, a.y + 0.9f, a.z}, concrete);
        B.quad({a.x, a.y - 1.4f, a.z}, {b.x, b.y - 1.4f, b.z}, b, a, dark);
      }
      B.quad(point(p, p.edgeR - p.shoulder, -1.4f), point(p, p.edgeL + p.shoulder, -1.4f), point(q, q.edgeL + q.shoulder, -1.4f),
             point(q, q.edgeR - q.shoulder, -1.4f), dark);
      if (i % 30 == 0) {
        Vec2 m = mid(p, 0);
        double ground = c.natural(m.x, m.y), top = p.z - 1.4;
        for (float l : {p.edgeR * 0.6f, p.edgeL * 0.6f}) {
          Vec2 o = mid(p, l);
          Vector3 lo = at3(o.x, o.y, ground - 1), hi = at3(o.x, o.y, top);
          float r = 0.8f;
          for (int k = 0; k < 4; ++k) {
            float a0 = k * PI / 2, a1 = (k + 1) * PI / 2;
            Vector3 d0{r * std::cos(a0), 0, r * std::sin(a0)}, d1{r * std::cos(a1), 0, r * std::sin(a1)};
            B.quad(Vector3Add(lo, d0), Vector3Add(lo, d1), Vector3Add(hi, d1), Vector3Add(hi, d0), k % 2 ? concrete : dark);
          }
        }
      }
    }
    // ---- a tunnel's portal: a concrete headwall across the hillside, with the tube's opening
    if (bool(p.zone & Z_TUNNEL) != bool(q.zone & Z_TUNNEL)) {
      const CoursePoint& r = (q.zone & Z_TUNNEL) ? q : p;
      const Color head = weathered(0x7E8184, wx, false, false);
      float wr = r.edgeR - r.shoulder - 0.5f, wl = r.edgeL + r.shoulder + 0.5f;
      auto at = [&](float l, float h) {
        return at3(r.x - l * std::sin(r.heading), r.y + l * std::cos(r.heading), r.z + r.cross * l + h);
      };
      B.quad(at(wr - 14, -2), at(wr, -2), at(wr, 13), at(wr - 14, 13), head);
      B.quad(at(wl, -2), at(wl + 14, -2), at(wl + 14, 13), at(wl, 13), head);
      B.quad(at(wr, 6), at(wl, 6), at(wl, 13), at(wr, 13), head);
    }
    // ---- tunnels: walls 0.5 m past the shoulders, a ceiling at 6 m, a slab over it
    if (covered) {
      const Color wall = hex(0x8C8F92), ceiling = hex(0x5E6266);
      float lr = p.edgeR - p.shoulder - 0.5f, ll = p.edgeL + p.shoulder + 0.5f, qr = q.edgeR - q.shoulder - 0.5f, ql = q.edgeL + q.shoulder + 0.5f;
      Vector3 pr = point(p, lr, 0), pl = point(p, ll, 0), qrr = point(q, qr, 0), qll = point(q, ql, 0);
      auto up = [](Vector3 v, float h) { return Vector3{v.x, v.y + h, v.z}; };
      B.quad(pr, qrr, up(qrr, 6), up(pr, 6), wall);
      B.quad(qll, pl, up(pl, 6), up(qll, 6), wall);
      B.quad(up(pr, 6), up(qrr, 6), up(qll, 6), up(pl, 6), ceiling);
      B.quad(up(pl, 6.6f), up(qll, 6.6f), up(qrr, 6.6f), up(pr, 6.6f), shade(wall, 0.8f));
    }
  }
  B.flush();
  out = std::move(B.out);
}

// A car, at its centre of mass, turned, pitched (nose up +) and rolled (right side down +).
void drawBody(Vector3 c, float yaw, float pitch, float roll, Color body, bool lights) {
  rlPushMatrix();
  rlTranslatef(c.x, c.y, c.z);
  rlRotatef(yaw * RAD2DEG, 0, 1, 0);
  rlRotatef(pitch * RAD2DEG, 0, 0, 1);
  rlRotatef(roll * RAD2DEG, 1, 0, 0);
  const float base = -0.55f;  // the ground, under the centre of mass
  if (lights) {
    glow(true);
    for (float s : {-0.62f, 0.62f}) {
      DrawCube({spec::HALF_L - 0.02f, base + 0.76f, s}, 0.08f, 0.16f, 0.36f, hex(0xFFF6DC));
      DrawCube({-spec::HALF_L + 0.02f, base + 0.73f, s}, 0.08f, 0.14f, 0.36f, hex(0xE0241C));
    }
    glow(false);
  }
  DrawCube({0, base + 0.2f + 0.36f, 0}, spec::LENGTH, 0.72f, 1.85f, body);
  DrawCube({-0.25f, base + 0.92f + 0.275f, 0}, 2.5f, 0.55f, 1.6f, shade(body, 0.45f));
  for (float a : {-spec::CENTER_OFFSET, spec::L - spec::CENTER_OFFSET})
    for (float s : {-0.8f, 0.8f}) DrawCube({a, base + 0.33f, s}, 0.66f, 0.66f, 0.26f, hex(0x18191B));
  rlPopMatrix();
}

void drawThings(const CourseWorld& w, Vector3 eye, bool dark, bool ego) {
  const Course& c = *w.course;
  const Weather& wx = w.weather;
  Vec2 e{eye.x, -eye.z};
  const float far2 = 320.f * 320.f;
  for (const Tree& t : c.trees) {
    if (dist2(t.p, e) > far2) continue;
    double z = c.height(t.p.x, t.p.y);
    Color bark = hex(0x4A3A2A), leaf = weathered(0x2F5A2E, wx, false, false);
    DrawCylinder(at3(t.p.x, t.p.y, z), std::max(0.12f, t.r * 0.6f), std::max(0.1f, t.r * 0.5f), t.h * 0.35f, 6, bark);
    DrawCylinder(at3(t.p.x, t.p.y, z + t.h * 0.25f), 0, t.h * 0.22f, t.h * 0.75f, 7, leaf);
  }
  for (const Cone& k : c.cones) {
    if (dist2(k.p, e) > far2) continue;
    Vector3 b = at3(k.p.x, k.p.y, c.height(k.p.x, k.p.y));
    DrawCylinder(b, 0.03f, 0.17f, 0.7f, 8, hex(0xF26A1B));
    DrawCylinder({b.x, b.y + 0.36f, b.z}, 0.11f, 0.13f, 0.1f, 8, hex(0xF2F2F2));
  }
  for (const Pothole& h : c.holes) {
    if (dist2(h.p, e) > far2) continue;
    int i;
    float l;
    if (!c.nearest(h.p.x, h.p.y, i, l)) continue;
    const CoursePoint& p = c.pts[i];
    Vector3 b = at3(h.p.x, h.p.y, p.z + p.cross * l + 0.035f);
    DrawCylinder(b, h.r, h.r, 0.01f, 12, shade(hex(surfaceColour(p.surface)), wx.wetness > 0 ? 0.35f : 0.55f));
  }
  // tunnel lamps: a row down the ceiling, lit day and night
  glow(true);
  for (size_t i = 0; i < c.pts.size(); i += 25) {
    const CoursePoint& p = c.pts[i];
    if (!(p.zone & Z_TUNNEL) || dist2({p.x, p.y}, e) > far2) continue;
    DrawCube(at3(p.x, p.y, p.z + 5.9f), 1.6f, 0.08f, 0.3f, hex(0xFFE9B0));
  }
  glow(false);
  // the other cars
  for (const CourseCar& o : w.traffic) {
    if (!o.live) continue;
    float q[4];
    w.poseOf(o, q);
    if (dist2({q[0], q[1]}, e) > far2) continue;
    drawBody(at3(q[0], q[1], q[2] + 0.55f), q[3], 0, 0, hex(o.color), dark);
  }
  float centre[3], yaw, pitch, roll;
  w.dyn.pose(centre, yaw, pitch, roll);
  if (ego) drawBody(at3(centre[0], centre[1], centre[2]), yaw, pitch, roll, hex(0xF7F7F5), dark);
}

void drawWater(const Course& c) {
  for (const Water& o : c.water) DrawCylinder(at3(o.p.x, o.p.y, o.level - 0.04f), o.r, o.r, 0.04f, 36, Fade(hex(0x3F6E8C), 0.75f));
}

}  // namespace

void CourseScene::build(const Course& c, const Weather& wx, bool cpuOnly) {
  unload();
  software = cpuOnly;
  if (!software && !matLoaded) mat = LoadMaterialDefault(), matLoaded = true;
  buildGround(c, wx, ground, !software);
  buildRoad(c, wx, road, !software);
  auto boxes = [](const std::vector<Mesh>& meshes, std::vector<BoundingBox>& out) {
    for (const Mesh& m : meshes) {
      BoundingBox b = GetMeshBoundingBox(m);
      b.min = Vector3Subtract(b.min, {1, 1, 1}), b.max = Vector3Add(b.max, {1, 1, 1});
      out.push_back(b);
    }
  };
  boxes(ground, groundBox), boxes(road, roadBox);
}

void CourseScene::unload() {
  auto release = [this](Mesh& m) {
    if (!software) UnloadMesh(m);
    else {
      MemFree(m.vertices);
      MemFree(m.colors);
      MemFree(m.indices);
    }
  };
  for (Mesh& m : ground) release(m);
  for (Mesh& m : road) release(m);
  ground.clear(), road.clear(), groundBox.clear(), roadBox.clear();
}

namespace {
// Whether a box is wholly outside the view: all eight corners beyond the same side of the clip
// volume (in clip space, where the view is -w <= x, y, z <= w). Then none of what is inside
// it can reach a pixel, and skipping it changes nothing on screen.
bool outOfView(const BoundingBox& b, const Matrix& m) {
  int out[6] = {0, 0, 0, 0, 0, 0};
  for (int k = 0; k < 8; ++k) {
    const float x = k & 1 ? b.max.x : b.min.x, y = k & 2 ? b.max.y : b.min.y, z = k & 4 ? b.max.z : b.min.z;
    const float cx = m.m0 * x + m.m4 * y + m.m8 * z + m.m12, cy = m.m1 * x + m.m5 * y + m.m9 * z + m.m13;
    const float cz = m.m2 * x + m.m6 * y + m.m10 * z + m.m14, cw = m.m3 * x + m.m7 * y + m.m11 * z + m.m15;
    out[0] += cx < -cw, out[1] += cx > cw, out[2] += cy < -cw, out[3] += cy > cw, out[4] += cz < -cw, out[5] += cz > cw;
  }
  for (int n : out)
    if (n == 8) return true;
  return false;
}
}  // namespace

void CourseScene::draw(const CourseWorld& w, Vector3 eye, bool ego) {
  const Weather here = w.weatherHere();
  float centre[3], yaw, pitch, roll;
  w.dyn.pose(centre, yaw, pitch, roll);
  Vec2 f = dirOf(yaw);
  Vector3 lamp = at3(centre[0] + f.x * 2.2f, centre[1] + f.y * 2.2f, centre[2] + 0.15f);
  beginSight(here, eye, lamp, Vector3Normalize({f.x, -0.06f, -f.y}), true);
  mat.shader = sightShader();
  rlDisableBackfaceCulling();  // walls and headwalls are seen from both sides
  // what DrawMesh will draw with: the camera's view, then its projection (the model is identity)
  const Matrix mvp = MatrixMultiply(rlGetMatrixModelview(), rlGetMatrixProjection());
  for (size_t i = 0; i < ground.size(); ++i)
    if (!outOfView(groundBox[i], mvp)) DrawMesh(ground[i], mat, MatrixIdentity());
  for (size_t i = 0; i < road.size(); ++i)
    if (!outOfView(roadBox[i], mvp)) DrawMesh(road[i], mat, MatrixIdentity());
  drawThings(w, eye, sightOf(here).headlights, ego);
  drawWater(*w.course);
  rlDrawRenderBatchActive();
  rlEnableBackfaceCulling();
  endSight();
}

// The windscreen camera, fixed to the body: 1.3 m up and FORWARD ahead of the rear axle, as
// in the city, but pitching and rolling with the car (the city's car does neither).
Camera3D courseCamera(const CourseWorld& w, float fovy) {
  float c[3], yaw, pitch, roll;
  w.dyn.pose(c, yaw, pitch, roll);
  const float cy = std::cos(yaw), sy = std::sin(yaw), cp = std::cos(pitch), sp = std::sin(pitch), cr = std::cos(roll), sr = std::sin(roll);
  const Vector3 fwd{cp * cy, cp * sy, sp};
  const Vector3 left0{-sy, cy, 0}, up0{-sp * cy, -sp * sy, cp};
  const Vector3 up{cr * up0.x - sr * left0.x, cr * up0.y - sr * left0.y, cr * up0.z - sr * left0.z};
  const float ahead = cam::FORWARD - spec::CENTER_OFFSET, above = cam::HEIGHT - 0.55f;
  const float px = c[0] + fwd.x * ahead + up.x * above, py = c[1] + fwd.y * ahead + up.y * above, pz = c[2] + fwd.z * ahead + up.z * above;
  Camera3D k{};
  k.position = at3(px, py, pz);
  k.target = at3(px + fwd.x * 10, py + fwd.y * 10, pz + fwd.z * 10);
  k.up = {up.x, up.z, -up.y};
  k.fovy = fovy;
  k.projection = CAMERA_PERSPECTIVE;
  return k;
}

void captureCourse(CameraRig& rig, const CourseWorld& w, CourseScene& scene, uint8_t* out) {
  const Color sky = sightOf(w.weather).sky;
  const float fovs[2] = {cam::WIDE_FOVY, cam::NARROW_FOVY};
  RenderTexture2D* target[2] = {&rig.rt, &rig.rt2};
  for (int k = 0; k < 2; ++k) {  // draw both, then read both (see CameraRig)
    Camera3D cam = courseCamera(w, fovs[k]);
    BeginTextureMode(*target[k]);
    ClearBackground(sky);
    BeginMode3D(cam);
    scene.draw(w, cam.position, false);
    EndMode3D();
    EndTextureMode();
  }
  for (int k = 0; k < 2; ++k) {
    uint8_t* img = out + k * cam::W * cam::H * 3;
    readCamera(*target[k], img);
    rainOnImage(w.weatherHere().rain, w.t, CourseWorld::DT, img, cam::W, cam::H, k + 1);
  }
}

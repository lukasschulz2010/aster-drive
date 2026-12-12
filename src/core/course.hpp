#pragma once
// Generated roads and off-road trails for the dynamic car (the spec's sections 1 and 2).
//
// A course is one long road (or trail) generated from a seed: a centreline of straights,
// clothoid transitions and arcs; a height profile designed over natural ground with a
// grade limit; banking in corners; and sections that change it (bridges over valleys,
// tunnels through ridges, construction zones with cones, damaged pavement with potholes,
// stretches without paint, unpaved stretches, on-ramps with merging traffic). Off the road
// is the natural ground itself. The physics drives on Course::ground (height, normal, surface,
// water), and the renderer draws the same heights and surfaces.
//
// This header has no physics types in it, so the renderer (raylib) can include it.
#include <cstdint>
#include <memory>
#include <string>
#include <vector>
#include "math.hpp"

enum class CourseKind : uint8_t { Highway, Urban, Suburban, Rural, Mountain, Offroad };
constexpr int COURSE_KINDS = 6;
const char* courseKindName(CourseKind k);
bool courseKindByName(const std::string& name, CourseKind& out);

// Section flags on a centreline sample.
enum : uint8_t {
  Z_BRIDGE = 1,        // a deck over a valley: off its edges is a fall
  Z_TUNNEL = 2,        // under a ridge: no rain, no wind, little light
  Z_CONSTRUCTION = 4,  // cones, a lane narrowed or closed, a lower limit
  Z_DAMAGED = 8,       // potholes and rough patches
  Z_UNMARKED = 16,     // no paint
  Z_UNPAVED = 32,      // gravel road
  Z_RAMP = 64,         // highway: an acceleration lane joins on the right
};

struct CoursePoint {
  float x = 0, y = 0, z = 0;  // centreline at the road surface, m
  float s = 0;                // m along the centreline
  float heading = 0, curvature = 0;
  float grade = 0;     // dz/ds
  float cross = 0;     // dz per metre to the left across the road: banking (into the bend) or a trail's side slope
  float edgeL = 0, edgeR = 0;  // paved edges, m left of the centreline (edgeR < 0)
  float shoulder = 0;  // m of shoulder beyond each paved edge
  float median = 0;    // highway: half-width of the grass median (paved from `median` outwards)
  float laneW = 3.5f;
  int lanes = 1;       // lanes each way (0: a trail, driven down the middle)
  int surface = 0;     // what the paved part (or the trail) is made of; dyn::SurfaceId
  float limit = 13.4f; // m/s
  float rough = 0;     // m: amplitude of bumps on the surface (damage, rock steps, uneven ground)
  float egoLane = 0;   // m left of the centreline where your car drives
  uint8_t zone = 0;
};

struct Cone { Vec2 p; };
struct Tree { Vec2 p; float r = 0.3f, h = 8; };
struct Pothole { Vec2 p; float r = 0.4f, depth = 0.08f; };
// Water standing in a hollow: a river under a bridge, a ford on a trail, a puddle.
struct Water { Vec2 p; float r = 10, level = 0; };

struct CourseSpec {
  CourseKind kind = CourseKind::Rural;
  uint64_t seed = 1;
  float length = 3000;  // m
};

struct Course {
  CourseSpec spec;
  std::vector<CoursePoint> pts;  // every STEP metres
  static constexpr float STEP = 1.0f;
  std::vector<Cone> cones;
  std::vector<Tree> trees;
  std::vector<Pothole> holes;
  std::vector<Water> water;
  int attempts = 0;  // generator restarts needed to keep the course from crossing itself

  void build(const CourseSpec& s);
  float length() const { return pts.empty() ? 0 : pts.back().s; }
  CoursePoint at(float s) const;  // interpolated; clamped to the ends
  // The centreline sample nearest (x, y) within `reach` m, and the signed offset (left +).
  // False if no part of the road is that close.
  bool nearest(float x, float y, int& index, float& lateral, float reach = 60) const;

  // The ground everywhere: road, shoulders, embankments, natural terrain.
  double height(double x, double y) const;
  int surface(double x, double y) const;
  double waterDepth(double x, double y) const;
  double natural(double x, double y) const;  // the ground as it was before the road
  // All of it at once, for the physics: height, the normal (unit, up), surface, water depth.
  void ground(double x, double y, double& h, double n[3], int& surf, double& water, uint8_t* zone = nullptr) const;

  // Internals, shared with course.cpp's helpers.
  struct Feature { int kind; float s, size, depth; };  // a valley (bridge or ford) or a ridge (tunnel)
  std::vector<Feature> features;
  // nearest()'s index: the centreline samples in each 5 m cell are cellPts[cellStart[c] ..
  // cellStart[c + 1]). The grid reaches 80 m past the road, further than nearest() ever looks.
  static constexpr float CELL = 5;
  std::vector<int> cellStart, cellPts;
  float gx0 = 0, gy0 = 0;
  int gw = 0, gh = 0;
  float hillAmp = 10, hillWave = 500;
};

// What the physics library drives on: a dyn::Terrain over a Course. Kept opaque here.
namespace dyn { struct Terrain; }
// snow: firm ground lies under packed snow (not in tunnels); wet: potholes hold water.
std::shared_ptr<const dyn::Terrain> courseTerrain(const Course& c, bool snow = false, bool wet = false);

uint32_t surfaceColour(int surface);  // for drawing
const char* surfaceName(int surface);

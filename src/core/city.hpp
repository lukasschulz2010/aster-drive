#pragma once
#include <vector>
#include "math.hpp"

// Step 2: a grid city of lanes, junction connectors, two-phase signals,
// buildings (with a closed outer wall) and a pedestrian network.

enum Turn : uint8_t { LEFT = 0, STRAIGHT = 1, RIGHT = 2 };
enum class Light : uint8_t { Green, Yellow, Red };  // scoped: raylib #defines RED/GREEN/YELLOW

inline Vec2 dirVec(int d) {  // heading index: 0 east, 1 north, 2 west, 3 south
  static const Vec2 v[4] = {{1, 0}, {0, 1}, {-1, 0}, {0, -1}};
  return v[d & 3];
}

struct Sample {
  Vec2 p;
  float heading = 0, curvature = 0;
};

struct Lane {
  std::vector<Sample> pts;  // evenly spaced, about every 0.5 m; the last one is the end
  float length = 0, step = 0.5f;
  bool express = false;
  bool connector = false;
  int node = -1;      // street lane: junction it ends at; connector: junction it crosses
  int dir = 0;        // heading index; connector: exit heading
  int inDir = 0;      // connector: entry heading
  int phase = 0;      // street lane: 0 east-west traffic, 1 north-south
  int signal = -1;    // street lane: signal guarding its stop line, -1 if none
  Turn turn = STRAIGHT;
  int from = -1, to = -1;      // connector: incoming and outgoing street lanes
  std::vector<int> next;       // street lane: its connectors; connector: {to}
  std::vector<int> conflicts;  // connector: connectors at the same junction it crosses or merges with
  std::vector<int> crosswalks; // connector: crosswalks (walk edges) its path runs over

  Sample at(float s) const;  // interpolated; extrapolates straight past either end
};

struct Signal {
  static constexpr float GREEN_T = 15, YELLOW_T = 3, ALLRED_T = 1;
  static constexpr float CYCLE = 2 * (GREEN_T + YELLOW_T + ALLRED_T);  // 38 s, no turn arrows
  int node = -1;
  float offset = 0;
  Light at(double t, int phase) const;
  float greenLeft(double t, int phase) const;  // seconds of green remaining, 0 if not green
  float timeLeft(double t, int phase) const;   // seconds until this phase's light changes
};

struct Node {
  Vec2 p;
  int gx = 0, gy = 0, degree = 0, signal = -1;
  bool arm[4] = {false, false, false, false};
  int inLane[4] = {-1, -1, -1, -1};   // street lane arriving here heading d
  int outLane[4] = {-1, -1, -1, -1};  // street lane leaving here heading d
};

struct Building {
  Vec2 c, half;
  float h = 10;
  uint32_t color = 0x999999;
};

struct WalkVertex {
  Vec2 p;
  std::vector<int> edges;
};

struct WalkEdge {
  int a = -1, b = -1;
  bool crosswalk = false;
  int node = -1, phase = 0;  // crosswalk: walk while this traffic phase is green
  std::vector<int> conns;    // crosswalk: connectors whose path runs over it
};

struct City {
  static constexpr int N = 4;              // 4x4 grid: 12 signalised junctions + 4 corner bends
  static constexpr float BLOCK = 80;       // m between junction centres
  static constexpr float LANE_W = 3.5f;    // one lane each way
  static constexpr float STOP = 6;         // stop line, m from the junction centre
  static constexpr float WALK = 5;         // sidewalk line, m from the road centre
  static constexpr float LOT_EDGE = 6.5f;  // where buildings may start

  std::vector<Node> nodes;
  std::vector<Lane> lanes;
  std::vector<int> streetLanes, connectors;
  std::vector<Signal> signals;
  std::vector<Building> buildings;
  std::vector<WalkVertex> walkV;
  std::vector<WalkEdge> walkE;

  bool metro = false;
  int side() const {return metro ? 6 : N;}
  void build(uint64_t seed, bool expanded = false);
  int nodeAt(int gx, int gy) const { return gy * side() + gx; }
  float extent() const { return (N - 1) * BLOCK; }
  Light lightAt(int lane, double t) const;  // Green for lanes without a signal
};

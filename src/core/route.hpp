#pragma once
#include <vector>
#include "city.hpp"

// A path through the lane graph with one running distance s along it.
// Every vehicle (yours and the traffic) drives a Route.
struct Route {
  const City* city = nullptr;
  std::vector<int> lanes;
  std::vector<double> start;  // s at which each lane begins

  void reset(const City* c, int lane);
  void push(int lane);
  double end() const;
  int indexAt(double s) const;
  Sample at(double s) const;
  // Nearest s to p, searched around guess. lateral > 0 means p is left of the path.
  double project(Vec2 p, double guess, float& lateral) const;
  // Append random turns until the route reaches untilS.
  void extendRandom(Rng& rng, double untilS);
};

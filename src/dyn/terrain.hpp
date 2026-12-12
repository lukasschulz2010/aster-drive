#pragma once
// The ground: a height, a normal, a surface and any standing water at every (x, y).
#include <functional>
#include "surface.hpp"

namespace dyn {

struct Ground {
  double h = 0;       // height, m
  Vec3 n{0, 0, 1};    // unit normal, pointing up
  int surface = ASPHALT;
  double water = 0;   // depth of standing water here, m (a puddle, or a ford)
};

struct Terrain {
  virtual ~Terrain() = default;
  virtual Ground at(double x, double y) const = 0;
};

// A plane with one surface. gx: rise per metre east (the grade when driving east);
// gy: rise per metre north (the bank).
struct Plane : Terrain {
  double gx = 0, gy = 0, h0 = 0, water = 0;
  int surface = ASPHALT;
  Ground at(double x, double y) const override {
    return {h0 + gx * x + gy * y, unit({-gx, -gy, 1}), surface, water};
  }
};

// Any height, surface and water given as functions; the normal comes from central differences.
struct FnTerrain : Terrain {
  std::function<double(double, double)> height = [](double, double) { return 0.0; };
  std::function<int(double, double)> surface = [](double, double) { return int(ASPHALT); };
  std::function<double(double, double)> water = [](double, double) { return 0.0; };
  double eps = 0.02;
  Ground at(double x, double y) const override {
    double dx = (height(x + eps, y) - height(x - eps, y)) / (2 * eps);
    double dy = (height(x, y + eps) - height(x, y - eps)) / (2 * eps);
    return {height(x, y), unit({-dx, -dy, 1}), surface(x, y), water(x, y)};
  }
};

}  // namespace dyn

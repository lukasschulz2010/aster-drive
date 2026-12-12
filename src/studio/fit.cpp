// Keep the physics headers separate from raylib's PI and colour macros.
#include "vehicle.hpp"
#include "fit.hpp"

namespace studio {
Fit fit(const char* name) {
  thread_local std::string cached;
  thread_local Fit f;
  if (!name || !*name) return {};
  if (name != cached) {
    dyn::VehicleParams params;
    if (!dyn::presetByName(name,params)) return {};
    dyn::Vehicle car(params);
    f={float(car.sprungHeight),{float(car.radius(0)),float(car.radius(2))}};
    cached=name;
  }
  return f;
}
}

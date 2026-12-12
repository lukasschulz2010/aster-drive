#include "surface.hpp"

namespace dyn {

// Friction: mid-range of the peak values commonly published for passenger tyres (see
// docs/physics.md for the ranges). Soft soils: Bekker and Mohr-Coulomb terrain values as
// tabulated in Wong, "Theory of Ground Vehicles" (dry sand, a clayey soil at 38% moisture,
// snow). They are representative, not a survey of any real place.
static const Surface TABLE[SURFACES] = {
    // name          mu    wet   slide stiff rr     loose soft   n    kc      kphi       c     phi     K      depth
    {"asphalt",      1.00, 0.70, 1.00, 1.00, 0.012, 0.00, false, 0,   0,      0,         0,    0,      0,     0},
    {"concrete",     0.95, 0.70, 1.00, 1.00, 0.011, 0.00, false, 0,   0,      0,         0,    0,      0,     0},
    {"gravel",       0.60, 0.55, 1.25, 0.50, 0.025, 0.20, false, 0,   0,      0,         0,    0,      0,     0},
    {"dirt",         0.68, 0.45, 1.10, 0.60, 0.030, 0.15, false, 0,   0,      0,         0,    0,      0,     0},
    {"grass",        0.45, 0.25, 1.00, 0.50, 0.070, 0.25, false, 0,   0,      0,         0,    0,      0,     0},
    {"rock",         0.80, 0.55, 1.00, 1.00, 0.020, 0.10, false, 0,   0,      0,         0,    0,      0,     0},
    {"mud",          0.30, 0.30, 1.00, 1.00, 0.030, 0.50, true,  0.5, 13190,  692150,    4140, 0.2269, 0.006, 0.25},
    {"sand",         0.55, 0.55, 1.00, 1.00, 0.030, 0.25, true,  1.1, 990,    1528430,   1040, 0.4887, 0.025, 1.00},
    {"packed snow",  0.30, 0.25, 0.90, 0.50, 0.030, 0.30, false, 0,   0,      0,         0,    0,      0,     0},
    {"deep snow",    0.36, 0.36, 1.00, 1.00, 0.030, 0.30, true,  1.6, 4370,   196720,    1030, 0.3438, 0.030, 0.15},
    {"ice",          0.10, 0.07, 0.70, 0.60, 0.012, 0.00, false, 0,   0,      0,         0,    0,      0,     0},
};

const Surface& surfaceInfo(int id) { return TABLE[id >= 0 && id < SURFACES ? id : ASPHALT]; }

double airDensityAt(double tempC, double altitudeM) {
  // International Standard Atmosphere pressure at altitude, ideal gas at the given temperature.
  double p = 101325.0 * std::pow(1 - 2.25577e-5 * altitudeM, 5.25588);
  return p / (287.05 * (tempC + 273.15));
}

Grip gripOf(int surface, double standingWaterM, const Environment& env) {
  const Surface* s = &surfaceInfo(surface);
  Grip g;
  double depth = s->depth;
  // Fresh snow buries whatever is underneath; a dusting only wets it.
  if (env.snowCover > 0.03 && standingWaterM <= 0) s = &surfaceInfo(SNOW_DEEP), depth = env.snowCover;
  double wet = clampd(env.wetness + (standingWaterM > 0 ? 1.0 : 0.0) + (env.snowCover > 0 ? 0.5 : 0.0), 0, 1);
  g.mu = lerp(s->mu, s->muWet, wet);
  g.slide = s->slide, g.stiff = s->stiff, g.rollRes = s->rollRes, g.looseBonus = s->looseBonus;
  g.soft = s->soft;
  if (s->soft) {
    g.n = s->n, g.kc = s->kc, g.kphi = s->kphi, g.cohesion = s->cohesion, g.shearK = s->shearK, g.depth = depth;
    g.phi = std::atan(std::tan(s->phi) * (1 - 0.25 * wet));  // wet soil shears more easily
  } else {
    g.waterMm = env.waterFilm + standingWaterM * 1000;
    if (env.temperature <= 0 && wet > 0) {  // a wet road below freezing is ice
      const Surface& ice = surfaceInfo(ICE);
      g.mu = lerp(g.mu, ice.mu, wet), g.slide = lerp(g.slide, ice.slide, wet), g.stiff = lerp(g.stiff, ice.stiff, wet);
      g.waterMm = 0;
    }
  }
  return g;
}

}  // namespace dyn

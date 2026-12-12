#pragma once
// What the ground is made of, and what the weather does to it.
#include "vec3.hpp"

namespace dyn {

enum SurfaceId { ASPHALT, CONCRETE, GRAVEL, DIRT, GRASS, ROCK, MUD, SAND, SNOW_PACKED, SNOW_DEEP, ICE, SURFACES };

struct Surface {
  const char* name;
  double mu, muWet;   // peak friction for the reference road tyre, dry and wet
  double slide;       // how much of the tyre's sliding/peak ratio survives here (ice < 1 < gravel)
  double stiff;       // slip-stiffness scale: a loose top layer shears before the tyre does
  double rollRes;     // rolling resistance coefficient at low speed
  double looseBonus;  // extra grip an off-road tread finds here, as a fraction
  bool soft;          // deformable: Bekker sinkage and Mohr-Coulomb traction
  double n, kc, kphi; // Bekker pressure-sinkage p = (kc / b + kphi) z^n, SI units
  double cohesion, phi, shearK;  // Pa, rad, m (Janosi-Hanamoto shear modulus)
  double depth;       // how deep the soft layer goes before firm ground, m
};
const Surface& surfaceInfo(int id);

// Air and weather, as the physics feels them (the simulation's Weather is turned into this).
struct Environment {
  double gravity = 9.80665;
  double airDensity = 1.225;  // kg/m3: 15 C at sea level
  Vec3 wind;                  // m/s, world frame: where the air is going
  double wetness = 0;         // 0 dry .. 1 soaked: hard surfaces go from mu to muWet
  double waterFilm = 0;       // mm of standing water on hard surfaces (hydroplaning)
  double temperature = 15;    // C: at or below 0 a wet road is ice
  double snowCover = 0;       // m of fresh snow lying on everything
};
double airDensityAt(double tempC, double altitudeM);  // ISA troposphere

// What the tyre model needs from the patch of ground under one wheel.
struct Grip {
  double mu = 1, slide = 1, stiff = 1, rollRes = 0.012, looseBonus = 0;
  double waterMm = 0;  // water on top of a hard surface, mm
  bool soft = false;
  double n = 1, kc = 0, kphi = 0, cohesion = 0, phi = 0, shearK = 0.02, depth = 0;
};
Grip gripOf(int surface, double standingWaterM, const Environment& env);

}  // namespace dyn

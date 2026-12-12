#pragma once
// One tyre's forces from its slip, its load and the ground under it.
#include "surface.hpp"

namespace dyn {

struct TireParams {
  double fz0 = 4000;      // nominal load, N
  double gripX = 1.0, gripY = 1.0;  // peak friction relative to the reference road tyre
  double loadSensX = 0.08, loadSensY = 0.12;  // fraction of grip lost per fz0 of extra load
  double cx = 1.5, cy = 1.3;        // Magic Formula shape factors
  double ex = 0.0, ey = -0.8;       // curvature factors
  double kx = 22;                   // longitudinal slip stiffness per unit load: dFx/dkappa = kx Fz
  double pKy1 = 21.5, pKy2 = 2.0;   // cornering stiffness = pKy1 fz0 sin(2 atan(Fz / (pKy2 fz0))), N/rad
  double relaxX = 0.20, relaxY = 0.45;  // relaxation lengths, m
  double offroad = 0;     // 0 road tread .. 1 mud-terrain: how much of a surface's looseBonus it gets
  double pressure = 240;  // kPa
  double tread = 7;       // mm
  double width = 0.225, radius = 0.33;
  double rate = 250000, damp = 500;  // vertical stiffness N/m and damping N s/m
};

struct TireOut {
  double fx = 0, fy = 0;  // N in the contact frame: forward, left
  double mu = 0;          // peak friction available here and now
  double sink = 0;        // m the wheel has sunk into soft ground
  double resist = 0;      // N of soil compaction resistance, opposing travel
  double rollRes = 0;     // rolling resistance coefficient at this speed
  double hydro = 0;       // 0..1 share of the contact patch riding on water
  double kxN = 0, kyN = 0;  // slip stiffnesses in use, N per unit slip (for low-speed damping)
  double peakSlip = 0.12;   // longitudinal slip where Fx peaks (soft ground has no peak: 95% of its limit)
  double peakSlipY = 0.15;  // the same for tan(slip angle) and Fy
};

// kappa: longitudinal slip (wR - vx) / |vx|. tanAlpha: lateral slip -vy / |vx|. Both may be the
// relaxed (transient) values. vx: the contact patch's forward speed. inRut: this wheel follows
// another in its track (soft ground is already compacted).
TireOut tireForces(const TireParams& t, const Grip& g, double fz, double kappa, double tanAlpha, double vx,
                   bool inRut);

double rollResAt(double f0, double v);  // rolling resistance coefficient at speed v, m/s

// Soft ground alone: sinkage and compaction resistance for a wheel under load (Bekker).
void bekker(const TireParams& t, const Grip& g, double fz, double& sink, double& resist);

}  // namespace dyn

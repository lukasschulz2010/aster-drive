// Four representative cars. Masses, dimensions, gearing and power are close to the production
// cars named in docs/physics.md; spring and damper rates are set from ride frequency and
// damping ratio, the way a chassis engineer would start.
#include "vehicle.hpp"

namespace dyn {

VehicleParams hatchback() {
  VehicleParams p;
  p.name = "hatchback";
  p.mass = 1280, p.unsprung[0] = 38, p.unsprung[1] = 34, p.frontWeight = 0.61, p.cgHeight = 0.54;
  p.inertia = {420, 1900, 2100};
  p.wheelbase = 2.62, p.track[0] = 1.54, p.track[1] = 1.52;
  p.wheelInertia[0] = p.wheelInertia[1] = 0.9;
  p.spring[0] = 24100, p.spring[1] = 19500;        // 1.25 / 1.45 Hz ride
  p.bump[0] = 1300, p.rebound[0] = 2550, p.bump[1] = 900, p.rebound[1] = 1800;  // ~0.33 of critical
  p.antiRoll[0] = 9000, p.antiRoll[1] = 3000;
  p.travelBump[0] = 0.08, p.travelBump[1] = 0.09, p.travelDroop[0] = 0.08, p.travelDroop[1] = 0.09;
  TireParams t;  // 195/65 R15
  t.fz0 = 3500, t.radius = 0.317, t.width = 0.195, t.rate = 200000, t.pressure = 230;
  p.tire[0] = p.tire[1] = t;
  p.brakeTorque[0] = 1700, p.brakeTorque[1] = 700, p.handbrakeTorque = 900;
  p.dragArea = 0.67, p.sideArea = 3.6;
  p.halfLength = 2.1, p.halfWidth = 0.87, p.clearance = 0.14, p.roofHeight = 1.45;
  PowertrainParams& d = p.powertrain;
  d.engine.torque = {{1000, 110}, {2000, 135}, {3000, 148}, {4000, 155}, {4500, 153},
                     {5000, 148}, {5600, 140}, {6000, 128}, {6500, 110}};
  d.engine.idle = 800, d.engine.redline = 6500, d.engine.limiter = 6700, d.engine.inertia = 0.14;
  d.engine.friction0 = 10, d.engine.friction1 = 0.028;
  d.gearbox = Gearbox::Manual;
  d.ratios = {3.78, 2.12, 1.36, 1.03, 0.84};
  d.reverse = 3.6, d.finalDrive = 4.24, d.efficiency = 0.92, d.shiftTime = 0.5;
  d.upLo = 2300, d.upHi = 6200, d.downLo = 1250, d.downHi = 2200;
  d.clutchCapacity = 260, d.drive = Drive::FWD;
  return p;
}

VehicleParams sedan() {
  VehicleParams p;
  p.name = "sedan";
  p.mass = 1570, p.unsprung[0] = 42, p.unsprung[1] = 46, p.frontWeight = 0.50, p.cgHeight = 0.52;
  p.inertia = {520, 2500, 2800};
  p.wheelbase = 2.85, p.track[0] = 1.58, p.track[1] = 1.60;
  p.wheelInertia[0] = 1.2, p.wheelInertia[1] = 1.3;
  p.spring[0] = 28000, p.spring[1] = 37800;        // 1.35 / 1.55 Hz
  p.bump[0] = 1600, p.rebound[0] = 3150, p.bump[1] = 1850, p.rebound[1] = 3650;
  p.antiRoll[0] = 14000, p.antiRoll[1] = 6000;
  TireParams t;  // 225/45 R18, a performance tyre
  t.fz0 = 4000, t.radius = 0.327, t.width = 0.225, t.rate = 260000, t.gripX = 1.05, t.gripY = 1.05;
  p.tire[0] = p.tire[1] = t;
  p.brakeTorque[0] = 2400, p.brakeTorque[1] = 1300, p.tcs = true;
  p.dragArea = 0.57, p.sideArea = 3.9;
  p.halfLength = 2.35, p.halfWidth = 0.91, p.clearance = 0.14, p.roofHeight = 1.44;
  PowertrainParams& d = p.powertrain;
  d.engine.torque = {{1000, 200}, {1350, 330}, {1550, 400}, {4400, 400}, {5000, 370},
                     {5500, 335}, {6000, 300}, {6500, 260}};
  d.engine.idle = 700, d.engine.redline = 6500, d.engine.limiter = 6800, d.engine.inertia = 0.18;
  d.engine.friction0 = 14, d.engine.friction1 = 0.035;
  d.gearbox = Gearbox::Automatic;
  d.ratios = {5.25, 3.36, 2.172, 1.72, 1.316, 1.0, 0.822, 0.64};
  d.reverse = 3.71, d.finalDrive = 2.81, d.efficiency = 0.92, d.shiftTime = 0.25;
  d.upLo = 1900, d.upHi = 6300, d.downLo = 1100, d.downHi = 2000;
  d.clutchCapacity = 600, d.stallRpm = 2500, d.lockupGear = 2, d.drive = Drive::RWD;
  return p;
}

VehicleParams electric() {
  VehicleParams p;
  p.name = "electric";
  p.mass = 1765, p.unsprung[0] = 45, p.unsprung[1] = 48, p.frontWeight = 0.47, p.cgHeight = 0.46;
  p.inertia = {560, 2700, 3000};
  p.wheelbase = 2.875, p.track[0] = p.track[1] = 1.58;
  p.wheelInertia[0] = p.wheelInertia[1] = 1.2;
  p.spring[0] = 28000, p.spring[1] = 42000;        // 1.3 / 1.5 Hz
  p.bump[0] = 1500, p.rebound[0] = 3000, p.bump[1] = 1950, p.rebound[1] = 3900;
  p.antiRoll[0] = 12000, p.antiRoll[1] = 3200;
  TireParams t;  // 235/45 R18
  t.fz0 = 4500, t.radius = 0.334, t.width = 0.235, t.rate = 260000, t.pressure = 290;
  p.tire[0] = p.tire[1] = t;
  p.brakeTorque[0] = 2300, p.brakeTorque[1] = 1250, p.tcs = true;
  p.dragArea = 0.51, p.sideArea = 4.0;
  p.halfLength = 2.35, p.halfWidth = 0.92, p.clearance = 0.14, p.roofHeight = 1.44;
  PowertrainParams& d = p.powertrain;
  d.electric = true;
  d.motor.torque = 340, d.motor.power = 194000, d.motor.regenTorque = 150, d.motor.regenPower = 70000;
  d.gearbox = Gearbox::Direct;
  d.ratios = {9.04};
  d.finalDrive = 1.0, d.efficiency = 0.95, d.drive = Drive::RWD;
  return p;
}

VehicleParams offroader() {
  VehicleParams p;
  p.name = "offroader";
  p.mass = 2250, p.unsprung[0] = 65, p.unsprung[1] = 72, p.frontWeight = 0.53, p.cgHeight = 0.74;
  p.inertia = {900, 3900, 4200};
  p.wheelbase = 2.79, p.track[0] = p.track[1] = 1.60;
  p.wheelInertia[0] = p.wheelInertia[1] = 2.6;
  p.spring[0] = 30800, p.spring[1] = 34200;        // 1.15 / 1.3 Hz, long travel
  p.bump[0] = 1900, p.rebound[0] = 3750, p.bump[1] = 1850, p.rebound[1] = 3700;
  p.antiRoll[0] = 26000, p.antiRoll[1] = 11000;      // about 8 degrees of roll per g
  p.travelBump[0] = 0.11, p.travelBump[1] = 0.12, p.travelDroop[0] = 0.12, p.travelDroop[1] = 0.13;
  TireParams t;  // 265/70 R17 all-terrain
  t.fz0 = 6000, t.radius = 0.401, t.width = 0.265, t.rate = 280000, t.pressure = 220, t.tread = 11;
  t.gripX = 0.92, t.gripY = 0.90, t.offroad = 0.7, t.kx = 18, t.pKy1 = 17, t.relaxX = 0.3, t.relaxY = 0.6;
  p.tire[0] = p.tire[1] = t;
  p.brakeTorque[0] = 3300, p.brakeTorque[1] = 1900, p.handbrakeTorque = 2500, p.tcs = true;
  p.dragArea = 1.10, p.sideArea = 5.5;
  p.halfLength = 2.4, p.halfWidth = 0.95, p.clearance = 0.24, p.roofHeight = 1.85;
  PowertrainParams& d = p.powertrain;
  d.engine.torque = {{1000, 280}, {2000, 340}, {3000, 370}, {4000, 380}, {4400, 376},
                     {5000, 360}, {5600, 340}, {6000, 300}};
  d.engine.idle = 700, d.engine.redline = 5600, d.engine.limiter = 5900, d.engine.inertia = 0.25;
  d.engine.friction0 = 20, d.engine.friction1 = 0.045, d.engine.cylinders = 6;
  d.gearbox = Gearbox::Automatic;
  d.ratios = {3.52, 2.04, 1.40, 1.00, 0.72};
  d.reverse = 3.22, d.finalDrive = 3.73, d.lowRange = 2.57, d.efficiency = 0.90, d.shiftTime = 0.35;
  d.upLo = 1900, d.upHi = 5400, d.downLo = 1100, d.downHi = 1900;
  d.clutchCapacity = 600, d.stallRpm = 2300, d.lockupGear = 2;
  d.drive = Drive::AWD, d.frontSplit = 0.4;
  d.centreDiff = Diff::LimitedSlip, d.rearDiff = Diff::LimitedSlip;
  return p;
}

bool presetByName(const std::string& name, VehicleParams& out) {
  if (name == "hatchback") return out = hatchback(), true;
  if (name == "sedan") return out = sedan(), true;
  if (name == "electric") return out = electric(), true;
  if (name == "offroader") return out = offroader(), true;
  return false;
}

}  // namespace dyn

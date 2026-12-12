#pragma once
// Engine or motor, clutch or torque converter, gearbox, differentials.
#include <utility>
#include <vector>
#include "vec3.hpp"

namespace dyn {

enum class Drive { FWD, RWD, AWD };
enum class Diff { Open, LimitedSlip, Locked };
enum class Gearbox { Automatic, Manual, Direct };

struct EngineParams {
  std::vector<std::pair<double, double>> torque;  // rpm, N m at full throttle
  double idle = 800, redline = 6500, limiter = 6700;  // rpm
  double inertia = 0.15;                       // kg m2: crank, flywheel, clutch cover
  double friction0 = 12, friction1 = 0.03;     // closed-throttle braking torque f0 + f1 w, N m
  double throttleTau = 0.10;                   // s, pedal to torque
  int cylinders = 4;
};

struct MotorParams {
  double torque = 340, power = 194000;         // N m up to base speed, then constant power, W
  double regenTorque = 150, regenPower = 70000;
  double inertia = 0.06, throttleTau = 0.03;
};

struct PowertrainParams {
  bool electric = false;
  EngineParams engine;
  MotorParams motor;
  Gearbox gearbox = Gearbox::Automatic;
  std::vector<double> ratios;                  // forward gears
  double reverse = 3.5, finalDrive = 4.0, lowRange = 1.0, efficiency = 0.92;
  double shiftTime = 0.30;                     // s with the drive interrupted
  double upLo = 2200, upHi = 6200, downLo = 1200, downHi = 2200;  // shift points at no / full throttle, rpm
  bool autoShift = true, autoClutch = true;    // manual gearbox: a robot works the lever / the pedal
  double clutchCapacity = 400;                 // N m: the clutch, or the converter's lock-up clutch
  double stallRpm = 2500;                      // converter: engine speed held against a stalled turbine
  int lockupGear = 2;                          // converter locks from this gear up
  Drive drive = Drive::FWD;
  double frontSplit = 0.4;                     // AWD: share of the torque sent forward
  Diff frontDiff = Diff::Open, rearDiff = Diff::Open, centreDiff = Diff::Open;
  double lsdPreload = 80, lsdBias = 0.35;      // limited slip: N m + share of the axle's torque
};

enum class Coupling { Free, Slipping, Converter, Locked };

struct PowertrainState {
  double engineW = 0;      // rad/s, engine or motor
  int gear = 1;            // -1 reverse, 0 neutral, 1.. forward
  int nextGear = 1;
  double shiftLeft = 0, sinceShift = 10;
  double shiftFrom = 0;  // automatic, between two forward gears: the ratio the shift started from
  double clutch = 0;       // engagement 0..1: the clutch, or the lock-up clutch
  Coupling coupling = Coupling::Free;
  bool limiter = false, stalled = false, lowRange = false;
  double throttle = 0;     // after pedal lag
  double idleI = 0, stallFor = 0;
  // read-outs
  double engineTorque = 0, driveTorque = 0, ratio = 0;
  double weight[4] = {0, 0, 0, 0};
};

struct DriveIn {
  double wheelW[4], load[4], inertia[4];  // rad/s; N m resisting each wheel (tyre + rolling + brake); kg m2
  double throttle = 0;   // what the engine is asked for (traction control may have eased it)
  double pedal = 0;      // what the driver's foot is doing: the shift schedule reads this
  double clutchPedal = 0, speed = 0;
  double groundW = 0;    // rad/s a driven wheel would turn without slipping
  double dragEase = 0;   // 0..1: ease off engine braking / regeneration by this much (the driven wheels are sliding)
  int selector = 1, shift = 0;
  bool lowRange = false;
};

double engineTorqueAt(const EngineParams& e, double rpm);  // full throttle
double motorTorqueAt(const MotorParams& m, double w);      // full pedal
double gearRatio(const PowertrainParams& p, const PowertrainState& s);
void converterTorques(const PowertrainParams& p, double pumpW, double turbineW, double& pump, double& turbine);
double shiftRatio(const PowertrainParams& p, double from, double to, double shiftLeft);  // engine turns per wheel turn; 0 in neutral
void startEngine(const PowertrainParams& p, PowertrainState& s);
// One step: picks the gear, finds the engine's torque and what reaches each wheel (torque[4],
// N m). The engine's own speed moves here unless it is locked to the wheels; then call
// syncPowertrain once the wheels have moved.
void stepPowertrain(const PowertrainParams& p, PowertrainState& s, const DriveIn& in, double dt, double torque[4]);
// Differentials that limit slip or lock, as velocity couplings after the wheels have moved.
void applyDiffs(const PowertrainParams& p, const PowertrainState& s, double wheelW[4], const double inertia[4],
                double dt);
void syncPowertrain(const PowertrainParams& p, PowertrainState& s, const double wheelW[4]);

}  // namespace dyn

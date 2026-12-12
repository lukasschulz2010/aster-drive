#pragma once
// A car as 15 degrees of freedom: the sprung body (6), each wheel's suspension travel (4) and
// spin (4), and the engine (1). Fixed time step, semi-implicit Euler. See docs/physics.md.
#include <string>
#include "powertrain.hpp"
#include "terrain.hpp"
#include "tire.hpp"

namespace dyn {

enum { FL = 0, FR = 1, RL = 2, RR = 3 };
inline int axleOf(int wheel) { return wheel / 2; }  // 0 front, 1 rear

struct VehicleParams {
  std::string name;
  double mass = 1500;            // kg, everything
  double unsprung[2] = {40, 40}; // kg per wheel, front / rear: wheel, tyre, hub, brake, half the links
  double frontWeight = 0.5;      // share of the static weight on the front axle
  double cgHeight = 0.5;         // m, whole car, above flat ground at rest
  Vec3 inertia{500, 2500, 2800}; // kg m2 of the sprung body about its own centre: roll, pitch, yaw
  double wheelbase = 2.7, track[2] = {1.55, 1.55};
  double wheelInertia[2] = {1.2, 1.2};  // kg m2 about the axle
  // suspension, at the wheel
  double spring[2] = {28000, 30000};    // N/m
  double bump[2] = {1500, 1500};        // N s/m while compressing
  double rebound[2] = {3000, 3000};     // N s/m while extending
  double antiRoll[2] = {10000, 4000};   // N per metre of left-right travel difference
  double travelBump[2] = {0.09, 0.10};  // m up from rest to the bump stop
  double travelDroop[2] = {0.09, 0.10}; // m down from rest to the rebound stop
  double stopRate = 250000;             // N/m, bump and rebound stops
  TireParams tire[2];
  // brakes
  double brakeTorque[2] = {2200, 1200}; // N m per wheel at full pedal
  double handbrakeTorque = 1500;        // N m per rear wheel
  double brakeTau = 0.06;               // s, pedal to pressure
  bool abs = true, tcs = false;
  // steering, at the road wheels
  double maxSteer = 0.61, steerRate = 0.8, ackermann = 1.0;
  // aerodynamics
  double dragArea = 0.62;               // Cd A, m2
  double sideArea = 4.0;                // Cy A for crosswind, m2
  double liftArea = 0.0;                // Cl A, m2 (negative: downforce)
  double pressureAhead = 0.2;           // m the side force acts ahead of the centre of mass
  // body shell, for when it touches the ground
  double halfLength = 2.3, halfWidth = 0.9, clearance = 0.15, roofHeight = 1.4;
  PowertrainParams powertrain;
};

// Representative production cars; the numbers and where they come from are in docs/physics.md.
VehicleParams hatchback();   // 1.6 petrol, front-wheel drive, 5-speed manual
VehicleParams sedan();       // 2.0 turbo petrol, rear-wheel drive, 8-speed automatic
VehicleParams electric();    // single motor, rear-wheel drive, single speed
VehicleParams offroader();   // 4.0 V6, four-wheel drive, 5-speed automatic with low range
bool presetByName(const std::string& name, VehicleParams& out);

struct Controls {
  double steer = 0;      // -1..1 of full lock, left positive
  double throttle = 0;   // 0..1
  double brake = 0;      // 0..1
  double handbrake = 0;  // 0..1
  double clutch = 0;     // manual with autoClutch off: 0 released, 1 pressed
  int shift = 0;         // manual with autoShift off: +1 / -1 asks for one gear up / down
  int selector = 1;      // 1 drive, 0 neutral, -1 reverse
  bool lowRange = false;
};

struct Fidelity {
  double dt = 0.001;       // s
  int contactSamples = 3;  // points along each tyre's footprint that feel the ground (1, 3 or 5)
};
inline Fidelity fidelity(int level) {  // 0 fast, 1 normal, 2 fine
  return level <= 0 ? Fidelity{0.002, 1} : level == 1 ? Fidelity{0.001, 3} : Fidelity{0.0005, 5};
}

struct WheelState {
  double travel = 0, travelRate = 0;  // suspension compression from rest, m (up is positive)
  double spin = 0;                    // rad/s
  double kappa = 0, tanAlpha = 0;     // relaxed slips
  double absCut = 1;                  // ABS: share of the asked-for brake torque let through
  double tcsBrake = 0;                // traction control: N m of brake on this wheel alone
  double tcsSlip = 0;                 // its slip as a multiple of what traction control allows
  Vec3 normal{0, 0, 1};               // ground normal where the tyre last touched
  // read-outs from the last step
  bool contact = false;
  double load = 0, fx = 0, fy = 0;    // N: normal, forward, left
  double slipRatio = 0, slipAngle = 0;  // as they are this instant; angle in rad
  double vx = 0, slipSpeed = 0;       // m/s: the hub's speed along the wheel, and the tread's over the ground
  double steer = 0;                   // rad
  double mu = 1, sink = 0, hydro = 0;
  double kxN = 0, kyN = 0;            // slip stiffnesses in use, N per unit slip
  double peakSlip = 0.12, peakSlipY = 0.15;  // slip ratio and tan(slip angle) at which this tyre grips hardest here
  double driveTorque = 0, brakeTorque = 0;
  int surface = ASPHALT;
  Vec3 centre, patch;                 // world
};

struct VehicleState {
  Vec3 pos, vel;        // sprung body's centre of mass, world
  Quat q;               // body -> world
  Vec3 omega;           // rad/s, body frame
  WheelState wheel[4];
  PowertrainState pt;
  double steer = 0, brake = 0, tcsCut = 1;
  double dragEase = 0;  // 0..1: how far engine braking or regeneration has been eased off (drag-torque control)
  double time = 0;
  // read-outs
  Vec3 accel;           // m/s2 in the body frame: x forward, y left
  double yaw = 0, pitch = 0, roll = 0;  // rad; pitch nose-up positive, roll right-side-down positive
  double speed = 0;     // m/s forward
  double sideslip = 0;  // rad at the centre of mass
  bool rolledOver = false, bodyContact = false;
  int shellWait = 0;    // steps until the body shell is next checked against the ground
  double hardestHit = 0;  // N, the largest bump-stop force this step
};

class Vehicle {
 public:
  VehicleParams p;
  VehicleState s;
  Fidelity fid;

  explicit Vehicle(const VehicleParams& params = VehicleParams{}, Fidelity f = Fidelity{});
  // Put the car at (x, y) facing `yaw`, sitting on the ground at its static ride height.
  void reset(double x, double y, double yaw, const Terrain& ground, double speed = 0);
  void step(const Controls& u, const Terrain& ground, const Environment& env);  // one fid.dt
  void advance(const Controls& u, const Terrain& ground, const Environment& env, double seconds);

  // derived geometry
  double sprungMass = 0;
  Vec3 mount[4];           // wheel centre in the body frame at rest
  double staticSpring[4];  // N carried by each spring at rest
  double staticLoad[4];    // N on each tyre at rest
  double sprungHeight = 0; // m, sprung centre of mass above the ground at rest
  double radius(int i) const { return p.tire[axleOf(i)].radius; }
  Vec3 forward() const { return rot(s.q, {1, 0, 0}); }
  double rpm() const { return s.pt.engineW * 30 / PI; }

 private:
  void derive();
};

}  // namespace dyn

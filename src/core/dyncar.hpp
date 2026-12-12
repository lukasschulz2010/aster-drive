#pragma once
// The dynamic car (src/dyn, docs/physics.md) standing in for the kinematic one in the city:
// the same Cmd goes in, the same Car pose comes out. Nothing from src/dyn is included here,
// so files that also include raylib (which #defines PI) can use it.
#include <memory>
#include <string>
#include "car.hpp"

// Weather and the state of the road. Only the dynamic car feels it; the cameras see it.
struct Weather {
  std::string name = "dry";
  float wetness = 0;            // 0 dry .. 1 soaked
  float waterMm = 0;            // standing water on the road, mm
  float tempC = 15;             // at or below 0 a wet road is ice
  float snowM = 0;              // fresh snow lying, m
  float windX = 0, windY = 0;   // m/s, where the air is going (east, north)
  int surface = 0;              // dyn::SurfaceId of the roads: 0 asphalt
  // what the cameras see (render.cpp); no effect on the car
  float fog = 0;                // 0 clear .. 1 dense
  float daylight = 1;           // 1 noon .. 0 night
  float rain = 0;               // 0 none .. 1 downpour
  float white = 0;              // 0 bare .. 1 everything under snow
};
// dry, damp, rain, storm, snow, ice, fog, dusk, night; join with '+', as in "rain+night".
bool weatherByName(const std::string& name, Weather& out);
const char* weatherNames();
// One weather from the training mix (domain randomization): dry 30%, rain 12, storm 5, snow 13,
// ice 5, fog 10, dusk 8, night 10, rain at night 7; fog density x0.7-1.3; wind 0-10 m/s from any
// direction. Courses and, with --mix, the city draw their weather here.
void drawWeather(Rng& r, Weather& out);
// Peak friction a reference road tyre finds on this road (dry asphalt: 1).
float roadFriction(const Weather& w);

// What the car is doing, for the dashboard, logs and replays. SI units, angles in radians.
struct Telemetry {
  const char* car = "";
  int cylinders = 4;  // for the engine sound
  float time = 0;
  float speed = 0, rpm = 0;
  int gear = 0;
  float engineTorque = 0, wheelTorque = 0;  // N m at the crank; N m summed over the driven wheels
  float throttle = 0, brake = 0, steer = 0; // pedals 0..1 as the car received them; road-wheel angle
  float accelAsked = 0;                     // m/s2 the driver wanted
  float wheelSpeed[4] = {}, suspension[4] = {}, slipRatio[4] = {}, slipAngle[4] = {}, load[4] = {}, friction[4] = {};
  float ax = 0, ay = 0, az = 0;             // body frame: forward, left, up
  float pitch = 0, roll = 0, yawRate = 0, sideslip = 0;
  float hydro = 0;                          // largest share of a contact patch riding on water
  bool abs = false, tcs = false, electric = false;
  float redline = 0;
};
const char* telemetryCsvHeader();
void telemetryCsvRow(const Telemetry& t, char* out, int size);

struct DynCar;

// Owns a DynCar and copies it when copied, so a World stays a value.
namespace dyn { struct Terrain; }

class DynCarBox {
 public:
  DynCarBox();
  ~DynCarBox();
  DynCarBox(const DynCarBox& o);
  DynCarBox& operator=(const DynCarBox& o);
  DynCarBox(DynCarBox&&) noexcept;
  DynCarBox& operator=(DynCarBox&&) noexcept;
  explicit operator bool() const { return (bool)p_; }
  bool create(const std::string& preset, int fidelity);  // false if there is no such car
  void place(const Car& c);                              // on the road at the kinematic car's pose
  void step(Car& c, Cmd cmd, float dt, const Weather& w);
  // On any ground (a generated course): placed on it, and driven over it. `ground` must
  // outlive the steps; null is the city's flat road.
  void place(const Car& c, const dyn::Terrain* ground);
  void step(Car& c, Cmd cmd, float dt, const Weather& w, const dyn::Terrain* ground);
  // A low-speed exercise on a level lot. The transmission, tyres and brake forces
  // are integrated by the same vehicle as a normal drive.
  void reverseStep(Car& car, float steer, float targetSpeed, float dt, const Weather& weather);
  void setLowRange(bool on);  // transfer case in low (cars that have one)
  bool hasLowRange() const;
  bool rolledOver() const;
  float maxSteer() const;
  const Telemetry& telemetry() const;
  float tyreGrip() const;
  // The steepest grade (rise over run) the driven wheels can climb at road friction mu, with
  // the load moved toward the rear axle by the slope: FWD mu f / (1 + mu h/L), RWD
  // mu (1 - f) / (1 - mu h/L), AWD mu (f: static front share, h: centre of mass height).
  float climbLimit(float mu) const;  // this car's tyres against a reference road tyre (the smaller of along and across)
  // For drawing: the body's centre (x, y, z), and its yaw, pitch and roll.
  void pose(float centre[3], float& yaw, float& pitch, float& roll) const;

 private:
  std::unique_ptr<DynCar> p_;
};

bool carPresetExists(const std::string& name);

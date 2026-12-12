#include "dyncar.hpp"
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <sstream>
#include "vehicle.hpp"

namespace {

dyn::Environment envOf(const Weather& w) {
  dyn::Environment e;
  e.wetness = w.wetness, e.waterFilm = w.waterMm, e.temperature = w.tempC, e.snowCover = w.snowM;
  e.wind = {w.windX, w.windY, 0};
  e.airDensity = dyn::airDensityAt(w.tempC, 0);
  return e;
}

bool oneWeather(const std::string& n, Weather& w) {
  if (n == "dry") return true;
  if (n == "damp") return w.wetness = std::max(w.wetness, 0.5f), true;
  if (n == "rain") return w.wetness = 1, w.waterMm = std::max(w.waterMm, 1.5f), w.rain = std::max(w.rain, 0.5f),
                          w.fog = std::max(w.fog, 0.2f), w.daylight = std::min(w.daylight, 0.7f), true;
  if (n == "storm") return w.wetness = 1, w.waterMm = std::max(w.waterMm, 6.f), w.rain = 1, w.windY = 15,
                           w.fog = std::max(w.fog, 0.4f), w.daylight = std::min(w.daylight, 0.5f), true;
  if (n == "snow") return w.surface = dyn::SNOW_PACKED, w.tempC = -3, w.white = 0.85f, w.fog = std::max(w.fog, 0.3f),
                          w.daylight = std::min(w.daylight, 0.85f), true;
  if (n == "ice") return w.wetness = 1, w.tempC = -2, true;
  if (n == "fog") return w.fog = 0.8f, true;
  if (n == "dusk") return w.daylight = std::min(w.daylight, 0.35f), true;
  if (n == "night") return w.daylight = 0.05f, true;
  return false;
}

}  // namespace

const char* weatherNames() { return "dry, damp, rain, storm, snow, ice, fog, dusk, night (join with +)"; }

bool weatherByName(const std::string& name, Weather& out) {
  Weather w;
  w.name = name;
  std::stringstream parts(name);
  std::string one;
  while (std::getline(parts, one, '+'))
    if (!oneWeather(one, w)) return false;
  out = w;
  return true;
}

void drawWeather(Rng& r, Weather& out) {
  static const char* names[] = {"dry", "rain", "storm", "snow", "ice", "fog", "dusk", "night", "rain+night"};
  static const float odds[] = {0.30f, 0.12f, 0.05f, 0.13f, 0.05f, 0.10f, 0.08f, 0.10f, 0.07f};
  float u = r.uniform(), acc = 0;
  int k = 0;
  for (; k < 8; ++k)
    if (u < (acc += odds[k])) break;
  weatherByName(names[k], out);
  out.fog = std::min(1.f, out.fog * r.uniform(0.7f, 1.3f));
  float wind = r.uniform(0, 10), dir = r.uniform(0, 2 * PI_F);
  out.windX = wind * std::cos(dir), out.windY = wind * std::sin(dir);
}

float roadFriction(const Weather& w) { return (float)dyn::gripOf(w.surface, 0, envOf(w)).mu; }

bool carPresetExists(const std::string& name) {
  dyn::VehicleParams p;
  return dyn::presetByName(name, p);
}

// ---------------------------------------------------------------- the car and its right foot

struct DynCar {
  dyn::Vehicle v;
  dyn::Plane road;       // the city is flat
  double integ = 0;      // m/s2: what the pedal controller has learned it must add
  double seen = 0;       // m/s2: the car's acceleration, smoothed over 0.1 s
  double expect = 0;     // m/s2: what the request should have produced by now, given the pedals' lag
  bool lowRange = false;
  Telemetry tel;
  DynCar(const dyn::VehicleParams& p, int level) : v(p, dyn::fidelity(level)) {}
};

namespace {

// What the pedals can reach right now, as force at the road (N): throttle floored, throttle
// closed (engine braking or regeneration, negative), brake pedal floored.
struct Reach {
  double full, closed, brake;
};

Reach reachOf(const dyn::Vehicle& v) {
  const dyn::PowertrainParams& P = v.p.powertrain;
  const dyn::PowertrainState& s = v.s.pt;
  const double r = v.radius(P.drive == dyn::Drive::FWD ? dyn::FL : dyn::RL);
  const double G = std::abs(dyn::gearRatio(P, s)) * P.efficiency / r;  // N at the road per N m at the crank
  Reach k;
  if (P.electric) {
    double fade = dyn::clampd((std::abs(v.s.speed) - 1.0) / 2.0, 0, 1);
    k.full = dyn::motorTorqueAt(P.motor, s.engineW) * G;
    k.closed = -std::min(P.motor.regenTorque, P.motor.regenPower / std::max(std::abs(s.engineW), 1.0)) * fade * G;
  } else {
    double rpm = s.engineW * 30 / dyn::PI;
    k.full = dyn::engineTorqueAt(P.engine, rpm) * G;
    k.closed = -(P.engine.friction0 + P.engine.friction1 * s.engineW) * G;
    // An automatic creeps: at a crawl the idling engine pushes through the converter, and
    // the foot has to be on the brake just to stand still.
    if (P.gearbox == dyn::Gearbox::Automatic && s.clutch < 1 && s.gear != 0) {
      double shaft = 0, pump, turbine;
      for (int i = 0; i < 4; ++i) shaft += s.weight[i] * v.s.wheel[i].spin;
      dyn::converterTorques(P, P.engine.idle * dyn::PI / 30, std::abs(dyn::gearRatio(P, s) * shaft), pump, turbine);
      k.closed = std::max(k.closed, turbine * (1 - s.clutch) * G);
    }
  }
  k.closed *= 1 - v.s.dragEase;      // drag-torque control has eased it off
  k.full = std::max(k.full, 500.0);  // in neutral or mid-shift there is still something to divide by
  k.brake = 2 * (v.p.brakeTorque[0] / v.radius(dyn::FL) + v.p.brakeTorque[1] / v.radius(dyn::RL));
  return k;
}

// The drivers in the city (rules, network, keyboard) ask for an acceleration. This is the
// right foot that gets it: the force that acceleration needs (mass, drag, rolling resistance)
// read back through what the pedals can reach, plus proportional and integral correction on
// the acceleration actually measured.
void pedals(DynCar& d, double ask, const dyn::Environment& env, dyn::Controls& u, double sinGrade) {
  const dyn::Vehicle& v = d.v;
  const double dt = v.fid.dt, m = v.p.mass, speed = v.s.speed;
  if (ask < 0.05 && std::abs(speed) < 0.25) {  // stopped and meant to be: hold it on the brake
    u.throttle = 0, u.brake = 0.4, d.integ = 0, d.expect = d.seen;
    return;
  }
  // Feedback compares the car with what the request should have produced by now (the
  // engine, the brakes and the measurement each lag about a tenth of a second), not with the
  // request itself: otherwise a change of mind is answered with a stamp on the pedal.
  d.expect += (ask - d.expect) * (dt / 0.2);
  // During a gear change the drive is interrupted whatever the pedal does. A foot that pressed
  // harder all through the shift would spin the wheels when the clutch came home.
  const bool shifting = v.s.pt.shiftLeft > 0;
  const double err = shifting ? std::min(0.0, d.expect - d.seen) : d.expect - d.seen;
  const Reach k = reachOf(v);
  const bool electric = v.p.powertrain.electric;
  double resist = 0.5 * env.airDensity * v.p.dragArea * speed * std::abs(speed) +
                  dyn::surfaceInfo(d.road.surface).rollRes * m * env.gravity * dyn::clampd(speed / 0.5, -1, 1);
  resist += m * env.gravity * sinGrade;  // the hill: zero on the city's flat road
  double F = m * (ask + 1.0 * err + d.integ) + resist;
  double thr = 0, brk = 0;
  if (F >= k.closed) {
    // Petrol: F = thr (full - closed) + closed. Electric: regeneration fades out over the
    // first tenth of the pedal, F = thr full - (1 - 10 thr) |closed| below that.
    if (!electric) thr = (F - k.closed) / (k.full - k.closed);
    else if (F < 0.1 * k.full) thr = (F - k.closed) / (k.full - 10 * k.closed);
    else thr = F / k.full;
  } else {
    brk = (k.closed - F) / k.brake;
  }
  // A driver hears the driven wheels spin and eases off (cars with traction control rarely
  // get this far): from 15% slip, down to a sixth of the pedal by 45%.
  double spin = 0;
  for (int i = 0; i < 4; ++i)
    if (v.s.pt.weight[i] > 0 && v.s.wheel[i].load > 0) spin = std::max(spin, v.s.wheel[i].slipRatio);
  const bool spinning = spin > 0.15 && thr > 0;
  if (spinning) thr = std::min(thr, 1.0) * dyn::clampd(1 - (spin - 0.15) / 0.3, 0.16, 1);
  u.throttle = dyn::clampd(thr, 0, 1), u.brake = dyn::clampd(brk, 0, 1);
  // The integral learns what the model above gets wrong (converter slip and creep, a
  // headwind, regeneration eased off). It stops learning when pushing harder cannot help:
  // more brake with every wheel already in ABS, more throttle with the driven wheels
  // spinning or traction control holding them. Fronts in ABS alone is not such a limit:
  // more pedal still reaches the rears.
  bool allAbs = true;
  for (int i = 0; i < 4; ++i) allAbs = allAbs && v.s.wheel[i].absCut < 0.999;
  bool tcs = v.s.tcsCut < 0.999 || spinning;
  for (int i = 0; i < 4; ++i) tcs = tcs || v.s.wheel[i].tcsBrake > 0;
  // That is about the throttle only: while the brake is on, easing it always helps (an
  // automatic creeping on ice with the fronts held and the rears spinning needs exactly that).
  const bool moreBrakeIsNoUse = err < 0 && (brk >= 1 || allAbs), moreThrottleIsNoUse = err > 0 && brk <= 0 && (thr >= 1 || tcs);
  if (!moreBrakeIsNoUse && !moreThrottleIsNoUse) d.integ = dyn::clampd(d.integ + 6.0 * err * dt, -6, 6);
  // What was learned braking is no guide to pulling away, nor the other way round.
  if (ask * d.integ < 0 && std::abs(ask) > 0.05) d.integ *= std::exp(-dt / 0.15);
}

void fill(DynCar& d, double ask) {
  const dyn::Vehicle& v = d.v;
  const dyn::VehicleState& s = v.s;
  Telemetry& t = d.tel;
  t.car = v.p.name.c_str(), t.cylinders = v.p.powertrain.engine.cylinders, t.time = (float)s.time;
  t.speed = (float)s.speed, t.rpm = (float)v.rpm(), t.gear = s.pt.gear;
  t.engineTorque = (float)s.pt.engineTorque, t.wheelTorque = 0;
  t.throttle = (float)s.pt.throttle, t.brake = (float)s.brake, t.steer = (float)s.steer, t.accelAsked = (float)ask;
  t.hydro = 0, t.abs = false, t.tcs = s.tcsCut < 0.999;
  for (int i = 0; i < 4; ++i) {
    const dyn::WheelState& w = s.wheel[i];
    t.wheelSpeed[i] = float(w.spin * v.radius(i)), t.suspension[i] = (float)w.travel;
    t.slipRatio[i] = (float)w.slipRatio, t.slipAngle[i] = (float)w.slipAngle;
    t.load[i] = (float)w.load, t.friction[i] = (float)w.mu;
    t.wheelTorque += (float)w.driveTorque;
    t.hydro = std::max(t.hydro, (float)w.hydro);
    t.abs = t.abs || w.absCut < 0.999, t.tcs = t.tcs || w.tcsBrake > 0;
  }
  t.ax = (float)s.accel.x, t.ay = (float)s.accel.y, t.az = (float)s.accel.z;
  t.pitch = (float)s.pitch, t.roll = (float)s.roll, t.yawRate = (float)s.omega.z, t.sideslip = (float)s.sideslip;
  t.electric = v.p.powertrain.electric;
  t.redline = t.electric ? 0 : (float)v.p.powertrain.engine.redline;
}

}  // namespace

DynCarBox::DynCarBox() = default;
DynCarBox::~DynCarBox() = default;
DynCarBox::DynCarBox(const DynCarBox& o) : p_(o.p_ ? std::make_unique<DynCar>(*o.p_) : nullptr) {}
DynCarBox& DynCarBox::operator=(const DynCarBox& o) {
  if (this != &o) p_ = o.p_ ? std::make_unique<DynCar>(*o.p_) : nullptr;
  return *this;
}
DynCarBox::DynCarBox(DynCarBox&&) noexcept = default;
DynCarBox& DynCarBox::operator=(DynCarBox&&) noexcept = default;

bool DynCarBox::create(const std::string& preset, int fidelity) {
  dyn::VehicleParams p;
  if (!dyn::presetByName(preset, p)) return false;
  p_ = std::make_unique<DynCar>(p, fidelity);
  return true;
}

void DynCarBox::place(const Car& c) { place(c, nullptr); }

void DynCarBox::place(const Car& c, const dyn::Terrain* ground) {
  DynCar& d = *p_;
  // Car (x, y) is the rear axle; the dynamic car is placed by its body's centre of mass.
  double ahead = -d.v.mount[dyn::RL].x;
  d.v.reset(c.x + ahead * std::cos(c.yaw), c.y + ahead * std::sin(c.yaw), c.yaw, ground ? *ground : d.road, c.v);
  d.integ = d.seen = d.expect = 0;
  fill(d, 0);
}

void DynCarBox::step(Car& c, Cmd cmd, float dt, const Weather& w) { step(c, cmd, dt, w, nullptr); }

void DynCarBox::step(Car& c, Cmd cmd, float dt, const Weather& w, const dyn::Terrain* ground) {
  DynCar& d = *p_;
  dyn::Vehicle& v = d.v;
  const dyn::Environment env = envOf(w);
  d.road.surface = w.surface;
  const dyn::Terrain& under = ground ? *ground : d.road;
  dyn::Controls u;
  u.steer = dyn::clampd(cmd.steer / v.p.maxSteer, -1, 1);
  u.lowRange = d.lowRange;
  const double ask = dyn::clampd(cmd.accel, -9, 4), h = v.fid.dt;
  // The slope along the car's heading, for the right foot's feed-forward (none in the city).
  double sinGrade = 0;
  if (ground) {
    dyn::Vec3 n = ground->at(v.s.pos.x, v.s.pos.y).n;
    double rise = -(n.x * std::cos(v.s.yaw) + n.y * std::sin(v.s.yaw)) / std::max(n.z, 0.2);
    sinGrade = rise / std::sqrt(1 + rise * rise);
  }
  for (int i = 0, n = std::max(1, (int)std::lround(dt / h)); i < n; ++i) {
    double before = v.s.speed;
    pedals(d, ask, env, u, sinGrade);
    v.step(u, under, env);
    d.seen += ((v.s.speed - before) / h - d.seen) * (h / 0.1);
  }
  dyn::Vec3 f = v.forward(), rear = v.s.pos + f * v.mount[dyn::RL].x;
  c.x = (float)rear.x, c.y = (float)rear.y, c.yaw = (float)v.s.yaw;
  c.v = (float)std::max(0.0, v.s.speed), c.steer = (float)v.s.steer;
  fill(d, ask);
}

void DynCarBox::reverseStep(Car& c,float steer,float target,float dt,const Weather& w) {
  auto& d=*p_;
  auto& v=d.v;
  const auto env=envOf(w);
  d.road.surface=w.surface;
  dyn::Controls u;
  u.selector=-1;
  u.steer=dyn::clampd(steer/v.p.maxSteer,-1,1);
  for(int j=0;j<int(std::lround(dt/v.fid.dt));j++) {
    double error=target+v.s.speed;
    if(v.s.pt.gear!=-1 || target<.03f) {u.brake=.45;u.throttle=0;}
    else {
      u.throttle=dyn::clampd(error*.25,0,.24);
      u.brake=dyn::clampd(.045-error*.32,0,.55);
    }
    v.step(u,d.road,env);
  }
  auto rear=v.s.pos+v.forward()*v.mount[dyn::RL].x;
  c={float(rear.x),float(rear.y),float(v.s.yaw),float(v.s.speed),float(v.s.steer)};
  fill(d,0);
}

void DynCarBox::setLowRange(bool on) { p_->lowRange = on && p_->v.p.powertrain.lowRange > 1; }
bool DynCarBox::hasLowRange() const { return p_->v.p.powertrain.lowRange > 1; }
bool DynCarBox::rolledOver() const { return p_->v.s.rolledOver; }
float DynCarBox::maxSteer() const { return (float)p_->v.p.maxSteer; }

float DynCarBox::tyreGrip() const {
  float g = 1e9f;
  for (const dyn::TireParams& t : p_->v.p.tire) g = std::min(g, (float)std::min(t.gripX, t.gripY));
  return g;
}

float DynCarBox::climbLimit(float mu) const {
  const dyn::VehicleParams& p = p_->v.p;
  const double f = p.frontWeight, h = p.cgHeight / p.wheelbase;
  switch (p.powertrain.drive) {
    case dyn::Drive::FWD: return float(mu * f / (1 + mu * h));
    case dyn::Drive::RWD: return float(mu * (1 - f) / std::max(0.2, 1 - mu * h));
    default: return mu;
  }
}

const Telemetry& DynCarBox::telemetry() const {
  static const Telemetry none;
  return p_ ? p_->tel : none;
}

void DynCarBox::pose(float centre[3], float& yaw, float& pitch, float& roll) const {
  const dyn::VehicleState& s = p_->v.s;
  centre[0] = (float)s.pos.x, centre[1] = (float)s.pos.y, centre[2] = (float)s.pos.z;
  yaw = (float)s.yaw, pitch = (float)s.pitch, roll = (float)s.roll;
}

const char* telemetryCsvHeader() {
  return "t,speed,rpm,gear,engine_torque,wheel_torque,throttle,brake,steer,accel_asked,ax,ay,az,pitch,roll,yaw_rate,"
         "sideslip,abs,tcs,hydro,"
         "wheel_speed_fl,wheel_speed_fr,wheel_speed_rl,wheel_speed_rr,susp_fl,susp_fr,susp_rl,susp_rr,"
         "slip_ratio_fl,slip_ratio_fr,slip_ratio_rl,slip_ratio_rr,slip_angle_fl,slip_angle_fr,slip_angle_rl,slip_angle_rr,"
         "load_fl,load_fr,load_rl,load_rr,mu_fl,mu_fr,mu_rl,mu_rr";
}

void telemetryCsvRow(const Telemetry& t, char* out, int size) {
  int n = std::snprintf(out, size, "%.2f,%.3f,%.0f,%d,%.1f,%.1f,%.3f,%.3f,%.4f,%.2f,%.3f,%.3f,%.3f,%.4f,%.4f,%.4f,%.4f,%d,%d,%.2f",
                        t.time, t.speed, t.rpm, t.gear, t.engineTorque, t.wheelTorque, t.throttle, t.brake, t.steer,
                        t.accelAsked, t.ax, t.ay, t.az, t.pitch, t.roll, t.yawRate, t.sideslip, (int)t.abs, (int)t.tcs,
                        t.hydro);
  const float* groups[] = {t.wheelSpeed, t.suspension, t.slipRatio, t.slipAngle, t.load, t.friction};
  const char* formats[] = {",%.3f", ",%.4f", ",%.4f", ",%.4f", ",%.0f", ",%.3f"};
  for (int g = 0; g < 6; ++g)
    for (int i = 0; i < 4 && n < size; ++i) n += std::snprintf(out + n, size - n, formats[g], groups[g][i]);
}

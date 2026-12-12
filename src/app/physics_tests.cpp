// `fsdsim physics-test`: every part of the vehicle physics against an equation it should obey.
// Each row prints what the simulation did, what the equation says, and the tolerance.
#include <chrono>
#include <cstdarg>
#include <cstdio>
#include <cstring>
#include <functional>
#include <string>
#include <thread>
#include <vector>
#include "../dyn/vehicle.hpp"

using namespace dyn;

namespace {

const double G0 = 9.80665, KMH = 3.6;

struct Report {
  int pass = 0, fail = 0;
  void section(const char* title) { std::printf("\n%s\n", title); }
  void mark(bool ok) { ok ? ++pass : ++fail; }
  // sim within `tol` (a fraction) of expect
  void near(const char* what, double sim, double expect, double tol, const char* unit) {
    double err = (sim - expect) / std::max(std::abs(expect), 1e-12);
    bool ok = std::abs(err) <= tol;
    std::printf("%s  %-58s %9.4g %-5s  equation %9.4g  %+6.1f%%  (tol %g%%)\n", ok ? "PASS" : "FAIL", what, sim, unit,
                expect, 100 * err, 100 * tol);
    mark(ok);
  }
  void between(const char* what, double sim, double lo, double hi, const char* unit) {
    bool ok = sim >= lo && sim <= hi;
    std::printf("%s  %-58s %9.4g %-5s  should be %.4g to %.4g\n", ok ? "PASS" : "FAIL", what, sim, unit, lo, hi);
    mark(ok);
  }
  void yes(const char* what, bool ok, const std::string& detail = "") {
    std::printf("%s  %-58s %s\n", ok ? "PASS" : "FAIL", what, detail.c_str());
    mark(ok);
  }
  void note(const std::string& text) { std::printf("      %s\n", text.c_str()); }
};

std::string fmt(const char* f, ...) {
  char buf[256];
  va_list ap;
  va_start(ap, f);
  std::vsnprintf(buf, sizeof buf, f, ap);
  va_end(ap);
  return buf;
}

// ---------------------------------------------------------------- little drivers for the tests

struct SpeedHold {  // PI on the pedals
  double integ = 0;
  void drive(Controls& u, double v, double target, double dt) {
    double e = target - v;
    integ = clampd(integ + 0.25 * e * dt, -0.2, 1);
    double c = 0.4 * e + integ;
    u.throttle = clampd(c, 0, 1), u.brake = clampd(-0.3 * c, 0, 1);
  }
};

// Left-hand circle of radius R centred on (0, R). Steering by delta moves the path sideways
// at v^2 delta / L, so the gains are scaled by L / v^2: the loop then closes at `w` rad/s
// whatever the speed.
struct CircleHold {
  double R, w, integ = 0;
  explicit CircleHold(double r, double bandwidth = 1.5) : R(r), w(bandwidth) {}
  double error(const Vehicle& v) const { return std::hypot(v.s.pos.x, v.s.pos.y - R) - R; }  // + is outside
  void drive(Controls& u, const Vehicle& v, double dt) {
    double dx = v.s.pos.x, dy = v.s.pos.y - R, d = std::hypot(dx, dy), e = d - R;
    double rate = (dx * v.s.vel.x + dy * v.s.vel.y) / d;
    double gain = v.p.wheelbase / sq(std::max(v.s.speed, 2.0));
    integ = clampd(integ + 0.2 * w * w * w * gain * e * dt, -0.4, 0.4);
    double steer = std::atan(v.p.wheelbase / R) + gain * (w * w * e + 2 * w * rate) + integ;
    u.steer = clampd(steer / v.p.maxSteer, -1, 1);
  }
};

// Follow y = path(x), heading along +x, with the Stanley law: point the front wheels along
// the path where the front axle is (read a tenth of a second ahead, since steering takes
// time to turn), plus atan(k e / v) for the axle's sideways error e.
Vec3 frontAxle(const Vehicle& v) { return v.s.pos + v.forward() * v.mount[FL].x; }
double follow(const Vehicle& v, const std::function<double(double)>& path) {
  Vec3 front = frontAxle(v);
  double xa = front.x + 0.1 * v.s.speed, tangent = std::atan((path(xa + 0.05) - path(xa - 0.05)) / 0.1);
  double steer = tangent - v.s.yaw + std::atan(2.5 * (path(front.x) - front.y) / (std::abs(v.s.speed) + 1));
  return clampd(steer / v.p.maxSteer, -1, 1);
}

double axleStiffness(const TireParams& t, double fzA, double fzB) {  // N/rad, two tyres
  auto c = [&](double fz) { return t.pKy1 * t.fz0 * std::sin(2 * std::atan(std::max(fz, 0.0) / (t.pKy2 * t.fz0))); };
  return c(fzA) + c(fzB);
}

double peakMu(const TireParams& t, const Grip& g, double fz) { return tireForces(t, g, fz, 0, 0, 0, false).mu; }

// ---------------------------------------------------------------- 1. statics

void statics(Report& r) {
  r.section("1. Standing still: weight split and ride height");
  for (auto make : {hatchback, sedan, electric, offroader}) {
    VehicleParams p = make();
    Vehicle v(p);
    Plane flat;
    Controls u;
    u.selector = 0;
    v.advance(u, flat, Environment{}, 3);
    double front = v.s.wheel[FL].load + v.s.wheel[FR].load, rear = v.s.wheel[RL].load + v.s.wheel[RR].load;
    r.near((p.name + ": front axle load").c_str(), front, p.frontWeight * p.mass * G0, 0.005, "N");
    r.near((p.name + ": total on the tyres = m g").c_str(), front + rear, p.mass * G0, 0.002, "N");
    r.between((p.name + ": body height off its design value").c_str(), (v.s.pos.z - v.sprungHeight) * 1000, -1, 1, "mm");
  }
}

// ---------------------------------------------------------------- 2. tyres and ground

void tyres(Report& r) {
  r.section("2. Tyre curves and ground (no car: the tyre function alone)");
  TireParams t = sedan().tire[0];
  Environment dry;
  Grip g = gripOf(ASPHALT, 0, dry);
  double peakX = 0, peakY = 0, circle = 0;
  for (double s = 0; s <= 1.0; s += 0.0005) {
    peakX = std::max(peakX, tireForces(t, g, t.fz0, s, 0, 20, false).fx);
    peakY = std::max(peakY, tireForces(t, g, t.fz0, 0, s, 20, false).fy);
  }
  for (double k = -1; k <= 1; k += 0.02)
    for (double a = -1; a <= 1; a += 0.02) {
      TireOut o = tireForces(t, g, t.fz0, k, a, 20, false);
      circle = std::max(circle, std::hypot(o.fx / peakX, o.fy / peakY));
    }
  r.near("peak longitudinal force / load, dry asphalt", peakX / t.fz0, 1.00 * t.gripX, 0.005, "");
  r.near("peak lateral force / load, dry asphalt", peakY / t.fz0, 1.00 * t.gripY, 0.005, "");
  r.near("slip stiffness dFx/dkappa at zero slip", tireForces(t, g, t.fz0, 1e-4, 0, 20, false).fx / 1e-4, t.kx * t.fz0,
         0.01, "N");
  r.near("cornering stiffness dFy/dalpha at zero slip", tireForces(t, g, t.fz0, 0, 1e-4, 20, false).fy / 1e-4,
         t.pKy1 * t.fz0 * std::sin(2 * std::atan(1 / t.pKy2)), 0.01, "N/rad");
  r.between("combined slip never leaves the friction ellipse", circle, 0.99, 1.0001, "");
  for (int surface : {ASPHALT, GRAVEL, SNOW_PACKED, ICE}) {
    Grip gs = gripOf(surface, 0, dry);
    double top = 0, at = 0;
    for (double s = 0.001; s < 1; s += 0.0002) {
      double f = tireForces(t, gs, t.fz0, s, 0, 20, false).fx;
      if (f > top) top = f, at = s;
    }
    r.near(fmt("slip where grip peaks on %s (ABS and traction control aim here)", surfaceInfo(surface).name).c_str(),
           tireForces(t, gs, t.fz0, 0, 0, 20, false).peakSlip, at, 0.01, "");
  }
  double lock = -tireForces(t, g, t.fz0, -1, 0, 20, false).fx / peakX;
  r.between("locked wheel keeps this share of peak grip", lock, 0.70, 0.85, "");

  Environment rain;
  rain.wetness = 1;
  r.near("peak friction, wet asphalt", peakMu(t, gripOf(ASPHALT, 0, rain), t.fz0), 0.70 * t.gripX, 0.005, "");
  Environment frost = rain;
  frost.temperature = -4;
  r.near("peak friction, wet road below freezing", peakMu(t, gripOf(ASPHALT, 0, frost), t.fz0), 0.10 * t.gripX, 0.005,
         "");
  // Hydroplaning: Horne's speed, and the dynamic-pressure share below it.
  Environment flood = rain;
  flood.waterFilm = 8;
  double vp = 6.36 * std::sqrt(t.pressure) / KMH;
  TireOut half = tireForces(t, gripOf(ASPHALT, 0, flood), t.fz0, 0, 0, 0.5 * vp, false);
  r.near("share of the patch afloat at half the hydroplaning speed", half.hydro, 0.25, 0.01, "");
  r.near("friction left at the full hydroplaning speed (8 mm of water)",
         tireForces(t, gripOf(ASPHALT, 0, flood), t.fz0, 0, 0, vp, false).mu, 0.05 * t.gripX, 0.02, "");
  r.note(fmt("Horne: hydroplaning at 6.36 sqrt(%.0f kPa) = %.0f km/h", t.pressure, vp * KMH));

  // Bekker, worked by hand for a 0.225 m x 0.66 m wheel carrying 4500 N on dry sand
  // (n 1.1, kc 0.99 kN/m^2.1, kphi 1528 kN/m^3.1): z = 0.1006 m, Rc = 1321 N.
  TireParams w;
  w.width = 0.225, w.radius = 0.33, w.pressure = 240;
  double z, rc;
  bekker(w, gripOf(SAND, 0, dry), 4500, z, rc);
  r.near("Bekker sinkage, dry sand", z, 0.1006, 0.005, "m");
  r.near("Bekker compaction resistance, dry sand", rc, 1321, 0.005, "N");
  double zLow, rcLow;
  w.pressure = 70;
  bekker(w, gripOf(SAND, 0, dry), 4500, zLow, rcLow);
  r.yes("airing the tyres down to 70 kPa cuts the resistance", rcLow < 0.8 * rc, fmt("%.0f N -> %.0f N", rc, rcLow));
  // Mohr-Coulomb: the most sand can give is c A + W tan(phi).
  Grip sand = gripOf(SAND, 0, dry);
  w.pressure = 240;
  TireOut dig = tireForces(w, sand, 4500, 5, 0, 3, false);
  double len = std::max(0.12, std::sqrt(2 * w.radius * z));
  r.near("most traction dry sand can give (Mohr-Coulomb)", dig.fx, sand.cohesion * w.width * len + 4500 * std::tan(sand.phi),
         0.01, "N");
}

// ---------------------------------------------------------------- 3. suspension

VehicleParams symmetricCar(double damper) {  // front = rear, so heave is a pure quarter-car mode
  VehicleParams p = hatchback();
  p.frontWeight = 0.5, p.unsprung[0] = p.unsprung[1] = 36;
  p.spring[0] = p.spring[1] = 22000;
  p.bump[0] = p.bump[1] = p.rebound[0] = p.rebound[1] = damper;
  p.antiRoll[0] = p.antiRoll[1] = 0;
  return p;
}

void suspension(Report& r) {
  r.section("3. Suspension: F = -kx - cv against an independent quarter-car solution");
  for (double c : {600.0, 1800.0}) {
    VehicleParams p = symmetricCar(c);
    Vehicle v(p);
    Plane flat;
    Controls u;
    u.selector = 0, u.handbrake = 1;
    v.advance(u, flat, Environment{}, 2);
    // Knock the body downwards at 0.3 m/s, wheels left where they are.
    const double z0 = v.s.pos.z, ms = v.sprungMass / 4, mu = 36, ks = 22000, kt = p.tire[0].rate, ct = p.tire[0].damp;
    v.s.vel.z = -0.3;
    for (auto& w : v.s.wheel) w.travelRate = 0.3;
    // The same thing as two masses and two springs, integrated here with RK4.
    double q[4] = {0, -0.3, 0, 0};  // zs, vs, zu, vu
    auto deriv = [&](const double* x, double* d) {
      double fs = ks * (x[0] - x[2]) + c * (x[1] - x[3]);
      d[0] = x[1], d[1] = -fs / ms, d[2] = x[3], d[3] = (fs - kt * x[2] - ct * x[3]) / mu;
    };
    double worstBody = 0, worstWheel = 0, ampBody = 0, ampWheel = 0;
    const double h = v.fid.dt;
    for (int i = 0; i < int(3 / h); ++i) {
      v.step(u, flat, Environment{});
      double k1[4], k2[4], k3[4], k4[4], x[4];
      deriv(q, k1);
      for (int j = 0; j < 4; ++j) x[j] = q[j] + 0.5 * h * k1[j];
      deriv(x, k2);
      for (int j = 0; j < 4; ++j) x[j] = q[j] + 0.5 * h * k2[j];
      deriv(x, k3);
      for (int j = 0; j < 4; ++j) x[j] = q[j] + h * k3[j];
      deriv(x, k4);
      for (int j = 0; j < 4; ++j) q[j] += h / 6 * (k1[j] + 2 * k2[j] + 2 * k3[j] + k4[j]);
      double zs = v.s.pos.z - z0, zu = zs + v.s.wheel[FL].travel;
      worstBody = std::max(worstBody, std::abs(zs - q[0])), ampBody = std::max(ampBody, std::abs(q[0]));
      worstWheel = std::max(worstWheel, std::abs(zu - q[2])), ampWheel = std::max(ampWheel, std::abs(q[2]));
    }
    double zeta = c / (2 * std::sqrt(ks * ms));
    r.between(fmt("body bounce vs quarter-car, damping ratio %.2f: worst gap", zeta).c_str(), 100 * worstBody / ampBody, 0, 2,
              "%");
    r.between(fmt("wheel motion vs quarter-car, damping ratio %.2f: worst gap", zeta).c_str(), 100 * worstWheel / ampWheel, 0,
              4, "%");
    if (c < 1000)
      r.note(fmt("ride frequency sqrt(k_ride / m) / 2pi = %.2f Hz, wheel hop sqrt((k + kt) / mu) / 2pi = %.1f Hz",
                 std::sqrt(ks * kt / (ks + kt) / ms) / (2 * PI), std::sqrt((ks + kt) / mu) / (2 * PI)));
  }

  {
    // Parked across a 30 degree bank, brakes on. The tyres carry W cos 30 square to the road
    // and hold W sin 30 along it; with less weight on them, springs and tyres let the body
    // rise by (1 - cos 30) of their static deflection.
    VehicleParams p = symmetricCar(1800);
    Vehicle v(p);
    Plane bank;
    bank.gy = std::tan(30 * PI / 180);
    v.reset(0, 0, 0, bank);
    Controls u;
    u.brake = 1, u.handbrake = 1, u.selector = 0;
    v.advance(u, bank, Environment{}, 6);
    double normal = 0, side = 0, W = p.mass * G0, c30 = std::cos(30 * PI / 180);
    for (auto& w : v.s.wheel) normal += w.load, side += w.fy;
    // The body leans downhill by `lean`, so its own axis is 30 + lean from vertical and the
    // springs carry m_s g cos(30 + lean); the tyres carry W cos 30.
    Vec3 n = bank.at(0, 0).n;
    double lean = std::acos(clampd(dot(rot(v.s.q, {0, 0, 1}), n), -1, 1));
    double hub = p.tire[0].radius - c30 * v.staticLoad[0] / p.tire[0].rate;
    double strut = v.sprungHeight - (p.tire[0].radius - v.staticLoad[0] / p.tire[0].rate) +
                   (1 - std::cos(30 * PI / 180 + lean)) * v.staticSpring[0] / p.spring[0];
    r.near("parked across a 30 degree bank: tyre loads square to the road = W cos 30", normal, W * c30, 0.003, "N");
    r.near("  sideways grip holding it there = W sin 30", std::abs(side), W * 0.5, 0.01, "N");
    r.near("  body height square to the road (it rises as springs and tyres unload)", dot(v.s.pos, n) * 1000,
           (hub + strut * std::cos(lean)) * 1000, 0.002, "mm");
    r.note(fmt("the body leans %.1f deg on its springs", lean * 180 / PI));
    r.between("  speed it creeps downhill", norm(v.s.vel) * 1000, 0, 0.5, "mm/s");
  }
  // A 6 cm hump: a long gentle one to crawl over (thrust barely pitches the car), then a
  // sharp speed bump taken at 40 km/h.
  const double H = 0.06, X0 = 30;
  for (double speed : {0.4, 11.0}) {
    const double LEN = speed < 1 ? 2.8 : 0.5;
    FnTerrain bump;
    bump.height = [&](double x, double) { return x > X0 && x < X0 + LEN ? H / 2 * (1 - std::cos(2 * PI * (x - X0) / LEN)) : 0.0; };
    VehicleParams p = sedan();
    Vehicle v(p);
    v.reset(X0 - (speed < 1 ? 3.5 : 12), 0, 0, bump, speed);
    SpeedHold hold;
    double pitchMax = 0, riseMax = 0, travelMax = 0, hit = 0;
    const double z0 = v.sprungHeight;
    for (int i = 0; i < int((speed < 1 ? 22 : 2.5) / v.fid.dt); ++i) {
      Controls u;
      hold.drive(u, v.s.speed, speed, v.fid.dt);
      v.step(u, bump, Environment{});
      pitchMax = std::max(pitchMax, v.s.pitch), riseMax = std::max(riseMax, v.s.pos.z - z0);
      travelMax = std::max(travelMax, v.s.wheel[FL].travel), hit = std::max(hit, v.s.hardestHit);
    }
    if (speed < 1) {
      r.near("crawling over a 6 cm hump: nose-up pitch = H / wheelbase", pitchMax, std::atan(H / p.wheelbase), 0.08, "rad");
    } else {
      r.between("6 cm speed bump at 40 km/h: body rises this share of it", riseMax / H, 0, 0.5, "");
      r.between("6 cm speed bump at 40 km/h: the wheel takes up this share", travelMax / H, 0.5, 1.3, "");
      r.note(fmt("bump stop force %.0f N (0 = never reached)", hit));
    }
  }
}

// ---------------------------------------------------------------- 4. braking

struct Stop {
  double distance, v0;
};
Stop brakeToRest(VehicleParams p, int surface, const Environment& env, double v0) {
  Vehicle v(p);
  Plane ground;
  ground.surface = surface;
  v.reset(0, 0, 0, ground, v0);
  Controls u;
  v.advance(u, ground, env, 0.3);
  Stop out{0, v.s.speed};
  double x0 = v.s.pos.x;
  u.brake = 1;
  for (int i = 0; i < int(120 / v.fid.dt) && v.s.speed > 0.05; ++i) v.step(u, ground, env);
  out.distance = v.s.pos.x - x0;
  return out;
}

void braking(Report& r) {
  r.section("4. Emergency braking: distance against v^2 / (2 mu g)");
  Environment dry, rain;
  rain.wetness = 1;
  for (auto make : {hatchback, sedan, electric, offroader}) {
    VehicleParams p = make();
    Stop s = brakeToRest(p, ASPHALT, dry, 100 / KMH);
    double ideal = sq(s.v0) / (2 * 1.00 * p.tire[0].gripX * G0);
    r.between((p.name + ": 100-0 km/h dry, ABS, as a multiple of the ideal").c_str(), s.distance / ideal, 0.97, 1.12, "");
    r.note(fmt("%.1f m (ideal %.1f m), mean %.2f g", s.distance, ideal, sq(s.v0) / (2 * s.distance) / G0));
  }
  VehicleParams p = sedan();
  Stop wet = brakeToRest(p, ASPHALT, rain, 100 / KMH);
  r.between("sedan: 100-0 km/h wet, ABS, as a multiple of the ideal", wet.distance / (sq(wet.v0) / (2 * 0.70 * p.tire[0].gripX * G0)),
            0.97, 1.12, "");
  r.note(fmt("%.1f m", wet.distance));
  Stop ice = brakeToRest(p, ICE, dry, 50 / KMH);
  r.between("sedan: 50-0 km/h on ice, ABS, as a multiple of the ideal", ice.distance / (sq(ice.v0) / (2 * 0.10 * p.tire[0].gripX * G0)),
            0.95, 1.15, "");
  r.note(fmt("%.1f m", ice.distance));
  // Without ABS the wheels lock and the tyre is down to its sliding friction.
  p.abs = false;
  Stop lock = brakeToRest(p, ASPHALT, dry, 100 / KMH);
  Grip g = gripOf(ASPHALT, 0, dry);
  double slide = -tireForces(p.tire[0], g, p.tire[0].fz0, -1, 0, 20, false).fx / p.tire[0].fz0;
  r.near("sedan: 100-0 km/h dry, wheels locked (no ABS)", lock.distance, sq(lock.v0) / (2 * slide * G0), 0.08, "m");

  // A flooded road: almost no grip above the hydroplaning speed, then it comes back as
  // 1 - (v / vp)^2. Integrate that law by hand and compare.
  Environment flood = rain;
  flood.waterFilm = 8;
  p = sedan();
  const double v0 = 32;
  Stop aqua = brakeToRest(p, ASPHALT, flood, v0);
  double vp = 6.36 * std::sqrt(p.tire[0].pressure) / KMH, d = 0;
  for (double v = aqua.v0; v > 0.05;) {
    double lift = clampd(sq(v / vp), 0, 1), mu = (0.70 * (1 - lift) + 0.05 * lift) * p.tire[0].gripX;
    double a = mu * G0 + 0.5 * 1.225 * p.dragArea * v * v / p.mass;  // rolling resistance is inside the tyre's mu
    d += v * 1e-3, v -= a * 1e-3;
  }
  r.near("sedan: 115-0 km/h through 8 mm of standing water", aqua.distance, d, 0.10, "m");
  r.yes("  ...which is far longer than on a merely wet road", aqua.distance > 1.5 * sq(aqua.v0) / (2 * 0.7 * 1.05 * G0),
        fmt("%.0f m vs %.0f m", aqua.distance, sq(aqua.v0) / (2 * 0.7 * 1.05 * G0)));
}

// ---------------------------------------------------------------- 5. acceleration and top speed

double rollingRadius(const VehicleParams& p, int ax) {
  double load = p.mass * G0 * (ax == 0 ? p.frontWeight : 1 - p.frontWeight) / 2;
  return p.tire[ax].radius - load / p.tire[ax].rate / 3;
}

// The textbook straight-line model (Gillespie, ch. 2), stepped by hand with two states: road
// speed and engine speed. Thrust is the smaller of what the powertrain sends and what the
// driven tyres can hold once acceleration has moved weight onto or off them; it works
// against drag and rolling resistance, on the car's mass plus its rotating parts. The clutch,
// the converter and the shift schedule follow the same laws as the car's, written out again
// here. No suspension, no tyre slip, no traction control.
double accelEstimate(const VehicleParams& p, double target) {
  const PowertrainParams& d = p.powertrain;
  const EngineParams& e = d.engine;
  const double RPM = 30 / PI;
  const int ax = d.drive == Drive::FWD ? 0 : 1, top = (int)d.ratios.size();
  const double R = rollingRadius(p, ax), W = p.mass * G0, L = p.wheelbase, h = p.cgHeight;
  const Grip road = gripOf(ASPHALT, 0, Environment{});
  const double wheels = (2 * p.wheelInertia[0] + 2 * p.wheelInertia[1]) / (R * R);  // kg
  const double undriven = d.drive == Drive::AWD ? 0 : 2 * p.wheelInertia[1 - ax] / (R * R);
  // The most the driven tyres can push with when acceleration `a` has shifted weight aft.
  auto grip = [&](double a) {
    double shift = p.mass * a * h / L, nf = W * p.frontWeight - shift, nr = W * (1 - p.frontWeight) + shift;
    double f = peakMu(p.tire[0], road, nf / 2) * nf, r = peakMu(p.tire[1], road, nr / 2) * nr;
    return d.drive == Drive::AWD ? f + r : ax == 0 ? f : r;
  };
  double v = 0, t = 0, we = d.electric ? 0 : e.idle / RPM, clutch = 0, shiftLeft = 0, sinceShift = 10;
  int gear = 1, nextGear = 1;
  bool home = d.gearbox == Gearbox::Direct;  // engine turning with the wheels, nothing slipping
  for (const double dt = 1e-3; v < target && t < 90; t += dt) {
    double G = (d.gearbox == Gearbox::Direct ? d.ratios[0] : d.ratios[gear - 1]) * d.finalDrive;
    if (d.gearbox == Gearbox::Automatic && shiftLeft > 0)  // the ratio slides through an automatic's shift
      G = shiftRatio(d, d.ratios[nextGear - 2], d.ratios[nextGear - 1], shiftLeft) * d.finalDrive;
    const double wIn = v / R * G, k = G * d.efficiency / R;  // N of thrust per N m at the gearbox input
    const double resist = 0.5 * 1.225 * p.dragArea * v * v + rollResAt(road.rollRes, v) * W;
    double aGrip = 0;
    for (int i = 0; i < 6; ++i) aGrip = (grip(aGrip) - resist) / (p.mass + undriven);
    const double pedal = 1 - std::exp(-t / (d.electric ? d.motor.throttleTau : e.throttleTau));
    double a;
    if (d.electric) {
      a = (pedal * motorTorqueAt(d.motor, wIn) * k - resist) / (p.mass + wheels + d.motor.inertia * G * k);
      v += std::min(a, aGrip) * dt;
      continue;
    }
    // gear lever
    if (shiftLeft > 0) {
      shiftLeft -= dt;
      if (shiftLeft <= d.shiftTime / 2) gear = nextGear;
      if (shiftLeft <= 0) shiftLeft = 0, sinceShift = 0;
    } else {
      sinceShift += dt;
      if (sinceShift >= 0.5 && gear < top && wIn * RPM > d.upHi) nextGear = gear + 1, shiftLeft = d.shiftTime;
    }
    const bool shifting = shiftLeft > 0, manual = d.gearbox == Gearbox::Manual;
    if (shifting) home = false;
    // engine
    double thr = pedal * (shifting ? (manual ? 0.0 : 0.4) : 1.0), fr = e.friction0 + e.friction1 * we;
    double Te = we * RPM > e.limiter ? -fr : thr * (engineTorqueAt(e, we * RPM) + fr) - fr;
    // clutch (manual) or lock-up clutch (automatic): how hard it is asked to grip
    double want, slip = we - wIn;
    if (manual) {
      want = shifting ? 0 : gear == 1 && !home ? clampd((we * RPM - (e.idle + 150 + 1800)) / 700, 0, 1) : 1;
      double rate = want > clutch ? 1 / 0.25 : 1 / 0.08;
      clutch += clampd(want - clutch, -rate * dt, rate * dt);
    } else {
      bool lock = gear >= d.lockupGear && !shifting && sinceShift > 0.4 && wIn * RPM > e.idle + 500 &&
                  (clutch > 0 || wIn > 0.85 * we);
      double rate = lock ? 1 / 0.4 : 1 / 0.1;
      clutch += clampd((lock ? 1.0 : 0.0) - clutch, -rate * dt, rate * dt);
    }
    if (home) {
      a = std::min((Te * k - resist) / (p.mass + wheels + e.inertia * G * k), aGrip);
      v += a * dt, we = v / R * G;
      continue;
    }
    // slipping: converter (Kotwicki, SAE 820393) and / or a friction clutch
    double Tp = 0, Tt = 0;
    if (!manual) {
      double ws = d.stallRpm / RPM, c = engineTorqueAt(e, d.stallRpm) / (3.4325e-3 * ws * ws) * (1 - clutch);
      double wp = std::max(we, 1.0), wt = wIn;
      if (wt < 0.9 * wp) {
        Tp = c * (3.4325e-3 * wp * wp + 2.2210e-3 * wp * wt - 4.6041e-3 * wt * wt);
        Tt = c * (5.7656e-3 * wp * wp + 0.3107e-3 * wp * wt - 5.4323e-3 * wt * wt);
      } else {
        Tp = Tt = c * (-6.7644e-3 * wp * wp + 32.0084e-3 * wp * wt - 25.2441e-3 * wt * wt);
      }
    }
    double Tc = d.clutchCapacity * clutch * sgn(slip);
    a = ((Tc + Tt) * k - resist) / (p.mass + wheels);
    if (a > aGrip) {  // more than the tyres hold: a driver (or traction control) feeds in only that much
      a = aGrip;
      if (manual) Tc = (aGrip * (p.mass + wheels) + resist) / k;
    }
    we = std::max(0.0, we + (Te - Tc - Tp) / e.inertia * dt);
    v += a * dt;
    if (clutch > 0 && !shifting && (we - v / R * G) * slip <= 0) home = true, we = v / R * G;
  }
  return t;
}

double topSpeedEstimate(const VehicleParams& p) {
  const PowertrainParams& d = p.powertrain;
  const double R = rollingRadius(p, d.drive == Drive::FWD ? 0 : 1), W = p.mass * G0;
  double best = 0;
  for (size_t g = 0; g < d.ratios.size(); ++g) {
    double G = d.ratios[g] * d.finalDrive;
    double limit = d.electric ? 150 : d.engine.limiter / (30 / PI) / G * R;
    for (double v = 10; v < limit; v += 0.02) {
      double torque = d.electric ? motorTorqueAt(d.motor, v / R * G) : engineTorqueAt(d.engine, v / R * G * 30 / PI);
      if (torque * G * d.efficiency / R > 0.5 * 1.225 * p.dragArea * v * v + rollResAt(0.012, v) * W) best = std::max(best, v);
    }
  }
  return best;
}

void acceleration(Report& r) {
  r.section("5. Acceleration from rest and top speed: against thrust, grip and drag stepped by hand");
  for (auto make : {hatchback, sedan, electric, offroader}) {
    VehicleParams p = make();
    p.tcs = true;  // a driver who doesn't just light up the tyres
    Vehicle v(p);
    Plane flat;
    Controls u;
    u.throttle = 1;
    double t100 = -1, t50 = -1;
    for (int i = 0; i < int(40 / v.fid.dt) && t100 < 0; ++i) {
      v.step(u, flat, Environment{});
      if (t50 < 0 && v.s.speed >= 50 / KMH) t50 = v.s.time;
      if (v.s.speed >= 100 / KMH) t100 = v.s.time;
    }
    r.near((p.name + ": 0-50 km/h").c_str(), t50, accelEstimate(p, 50 / KMH), 0.08, "s");
    r.near((p.name + ": 0-100 km/h").c_str(), t100, accelEstimate(p, 100 / KMH), 0.06, "s");
  }
  for (auto make : {sedan, electric}) {
    VehicleParams p = make();
    double expect = topSpeedEstimate(p);
    Vehicle v(p);
    Plane flat;
    v.reset(0, 0, 0, flat, 0.93 * expect);
    Controls u;
    u.throttle = 1;
    v.advance(u, flat, Environment{}, 90);
    r.near((p.name + ": top speed (thrust = drag + rolling resistance)").c_str(), v.s.speed * KMH, expect * KMH, 0.03, "km/h");
  }
}

// ---------------------------------------------------------------- 6. engine, gearbox, differential

void powertrain(Report& r) {
  r.section("6. Engine, gearbox and differential");
  auto peakPower = [](const EngineParams& e) {
    double best = 0;
    for (double rpm = 800; rpm <= e.limiter; rpm += 10) best = std::max(best, engineTorqueAt(e, rpm) * rpm * PI / 30);
    return best / 1000;
  };
  r.near("hatchback: peak power off the torque curve (140 N m at 5600)", peakPower(hatchback().powertrain.engine), 82.1, 0.005, "kW");
  r.near("sedan: peak power off the torque curve (370 N m at 5000)", peakPower(sedan().powertrain.engine), 193.7, 0.005, "kW");
  Plane flat;
  Environment env;
  {
    Vehicle v(hatchback());
    Controls u;
    u.selector = 0;
    v.advance(u, flat, env, 4);
    r.between("hatchback: idle speed in neutral", v.rpm(), 770, 830, "rpm");
    u.throttle = 1;
    double top = 0;
    for (int i = 0; i < 4000; ++i) v.step(u, flat, env), top = std::max(top, v.rpm());
    r.between("hatchback: flat out in neutral, the limiter holds it at", top, 6700, 6790, "rpm");
    r.between("  ...and it stays up against the limiter", v.rpm(), 6400, 6790, "rpm");
  }
  {
    // Full throttle in 2nd with the clutch home: what reaches the wheels is
    // eta G (Te - Ie dwe/dt), the engine's torque less what spins the engine up.
    VehicleParams p = hatchback();
    p.powertrain.autoShift = false, p.tcs = true;
    Vehicle v(p);
    v.reset(0, 0, 0, flat, 12);
    v.s.pt.gear = v.s.pt.nextGear = 2, v.s.pt.ratio = gearRatio(p.powertrain, v.s.pt);
    v.s.pt.engineW = v.s.pt.ratio * v.s.wheel[FL].spin;
    Controls u;
    u.throttle = 1;
    v.advance(u, flat, env, 1.0);
    double w0 = v.s.pt.engineW;
    v.step(u, flat, env);
    double rate = (v.s.pt.engineW - w0) / v.fid.dt, G = v.s.pt.ratio;
    r.yes("hatchback: 2nd gear, clutch locked", v.s.pt.coupling == Coupling::Locked && v.s.pt.gear == 2, fmt("%.0f rpm", v.rpm()));
    r.near("  wheel torque = eta G (Te - Ie dw/dt)", v.s.pt.driveTorque,
           p.powertrain.efficiency * G * (v.s.pt.engineTorque - p.powertrain.engine.inertia * rate), 0.01, "N m");
    r.near("  road speed for this rpm (ratio, final drive, rolling radius)", v.s.speed,
           v.s.pt.engineW / G * rollingRadius(p, 0) / (1 + v.s.wheel[FL].slipRatio), 0.01, "m/s");
    // Lift off: the engine's friction, through the gears, slows the car.
    u.throttle = 0;
    v.advance(u, flat, env, 0.4);
    double v0 = v.s.speed, wMid = 0;
    int n = int(0.6 / v.fid.dt);
    for (int i = 0; i < n; ++i) v.step(u, flat, env), wMid += v.s.pt.engineW / n;
    double decel = (v0 - v.s.speed) / 0.6, R = rollingRadius(p, 0), vm = 0.5 * (v0 + v.s.speed);
    const EngineParams& e = p.powertrain.engine;
    double meff = p.mass + (4 * p.wheelInertia[0] + e.inertia * G * G * p.powertrain.efficiency) / (R * R);
    double expect = ((e.friction0 + e.friction1 * wMid) * G * p.powertrain.efficiency / R + 0.5 * 1.225 * p.dragArea * vm * vm +
                     rollResAt(0.012, vm) * p.mass * G0) / meff;
    r.near("  engine braking on a closed throttle", decel, expect, 0.06, "m/s2");
  }
  {
    VehicleParams p = electric();
    Vehicle v(p);
    v.reset(0, 0, 0, flat, 22);
    Controls u;
    v.advance(u, flat, env, 0.5);
    double v0 = v.s.speed;
    v.advance(u, flat, env, 0.6);
    double vm = 0.5 * (v0 + v.s.speed), R = rollingRadius(p, 1), G = p.powertrain.ratios[0];
    const MotorParams& m = p.powertrain.motor;
    double regen = std::min(m.regenTorque, m.regenPower / (vm / R * G));
    double meff = p.mass + (4 * p.wheelInertia[0] + m.inertia * G * G * p.powertrain.efficiency) / (R * R);
    r.near("electric: lift-off regeneration (power-limited at this speed)", (v0 - v.s.speed) / 0.6,
           (regen * G * p.powertrain.efficiency / R + 0.5 * 1.225 * p.dragArea * vm * vm + rollResAt(0.012, vm) * p.mass * G0) / meff,
           0.06, "m/s2");
  }
  {
    // Left wheels on ice, right on asphalt. An open differential gives both sides the same
    // torque, so the asphalt wheel can push no harder than the ice wheel (plus whatever is
    // spinning the ice wheel up). A locked one, or a brake on the spinning wheel, frees it.
    FnTerrain split;
    split.surface = [](double, double y) { return y > 0 ? int(ICE) : int(ASPHALT); };
    struct Run {
      double accel, left, right, spinUp;
    };
    auto run = [&](Diff diff, bool tcs) {
      VehicleParams p = sedan();
      p.tcs = tcs, p.powertrain.rearDiff = diff;
      Vehicle v(p);
      v.reset(0, 0, 0, split);
      Controls u;
      u.throttle = 0.35;
      auto line = [](double) { return 0.0; };
      double v0 = 0, wl = 0, wr = 0, fl = 0, fr = 0;
      for (int i = 0; i < 2500; ++i) {
        u.steer = follow(v, line);
        v.step(u, split, env);
        if (i == 999) v0 = v.s.speed, wl = v.s.wheel[RL].spin, wr = v.s.wheel[RR].spin;
        if (i >= 1000) fl += v.s.wheel[RL].fx / 1500, fr += v.s.wheel[RR].fx / 1500;
      }
      double al = (v.s.wheel[RL].spin - wl) / 1.5, ar = (v.s.wheel[RR].spin - wr) / 1.5;
      return Run{(v.s.speed - v0) / 1.5, fl, fr, p.wheelInertia[1] * (al - ar) / rollingRadius(p, 1)};
    };
    Run open = run(Diff::Open, false), locked = run(Diff::Locked, false), braked = run(Diff::Open, true);
    r.near("sedan, left wheels on ice, open diff: asphalt wheel's push", open.right, open.left + open.spinUp, 0.05, "N");
    r.note(fmt("= the ice wheel's push (%.0f N) + what spins the ice wheel up (%.0f N)", open.left, open.spinUp));
    r.yes("  locking the differential lets the asphalt wheel pull", locked.accel > 4 * open.accel,
          fmt("%.2f -> %.2f m/s2", open.accel, locked.accel));
    r.yes("  so does traction control, by braking the spinning wheel", braked.accel > 3 * open.accel,
          fmt("%.2f -> %.2f m/s2", open.accel, braked.accel));
  }
}

// ---------------------------------------------------------------- 7. cornering

struct Cornering {
  double steer = 0, roll = 0, ay = 0, error = 0;
};
Cornering holdCircle(const VehicleParams& p, double R, double speed, int surface, double seconds) {
  Vehicle v(p);
  Plane ground;
  ground.surface = surface;
  v.reset(0, 0, 0, ground, speed);
  CircleHold wheel(R);
  SpeedHold pedals;
  Cornering c;
  int n = 0;
  for (int i = 0; i < int(seconds / v.fid.dt); ++i) {
    Controls u;
    wheel.drive(u, v, v.fid.dt);
    pedals.drive(u, v.s.speed, speed, v.fid.dt);
    v.step(u, ground, Environment{});
    if (v.s.time > seconds - 4)
      ++n, c.steer += v.s.steer, c.roll += v.s.roll, c.ay += v.s.speed * v.s.omega.z, c.error += wheel.error(v);
  }
  c.steer /= n, c.roll /= n, c.ay /= n, c.error /= n;
  return c;
}

struct RollModel {  // roll stiffness and the moment that works on it, from the parameters
  double kf, kr, moment, gravity;
  RollModel(const Vehicle& v, double ay) {
    const VehicleParams& p = v.p;
    auto series = [&](int ax) {  // springs and bar, in series with the tyres they stand on
      double susp = (p.spring[ax] / 2 + p.antiRoll[ax]) * sq(p.track[ax]), tyre = p.tire[ax].rate / 2 * sq(p.track[ax]);
      return susp * tyre / (susp + tyre);
    };
    kf = series(0), kr = series(1);
    double hubs = 2 * p.unsprung[0] * p.tire[0].radius + 2 * p.unsprung[1] * p.tire[1].radius;
    moment = (v.sprungMass * v.sprungHeight + hubs) * ay;
    gravity = v.sprungMass * G0 * v.sprungHeight;  // the leaning body's own weight adds to the moment
  }
  double roll() const { return moment / (kf + kr - gravity); }
  double transfer(int ax, double track) const { return roll() * (ax == 0 ? kf : kr) / track; }  // N moved to the outer wheel
};

void cornering(Report& r) {
  r.section("7. Cornering on a 50 m circle: steer angle, roll and the grip limit");
  auto openDiffs = [](VehicleParams p) {
    p.powertrain.frontDiff = p.powertrain.rearDiff = p.powertrain.centreDiff = Diff::Open;
    return p;
  };
  for (auto make : {hatchback, sedan, electric, offroader}) {
    // Limited-slip differentials resist the wheels turning at different speeds, which the
    // bicycle model knows nothing about: open them here and look at what they do below.
    VehicleParams p = openDiffs(make());
    Vehicle ref(p);
    const double R = 50, L = p.wheelbase;
    Cornering slow = holdCircle(p, R, 4, ASPHALT, 16);
    r.near((p.name + ": steer at walking pace = wheelbase / radius").c_str(), slow.steer, std::atan(L / R), 0.015, "rad");
    Cornering c = holdCircle(p, R, std::sqrt(2.5 * R), ASPHALT, 18);  // 0.25 g
    // Bicycle model: steer = L/R + K ay with K = mf/Cf - mr/Cr, each axle's cornering
    // stiffness taken at its two tyres' loads once weight has moved to the outside.
    RollModel rm(ref, c.ay);
    double mf = p.mass * p.frontWeight, mr = p.mass - mf;
    double df = rm.transfer(0, p.track[0]), dr = rm.transfer(1, p.track[1]);
    double Cf = axleStiffness(p.tire[0], mf * G0 / 2 + df, mf * G0 / 2 - df), Cr = axleStiffness(p.tire[1], mr * G0 / 2 + dr, mr * G0 / 2 - dr);
    double K = mf / Cf - mr / Cr;
    r.near("  steer at 0.25 g = L/R + K ay (understeer gradient)", c.steer, L / R + K * c.ay, 0.03, "rad");
    r.near("  body roll at 0.25 g = moment / roll stiffness", c.roll, rm.roll(), 0.03, "rad");
    r.note(fmt("understeer gradient %.2f deg/g, roll gradient %.1f deg/g", K * G0 * 180 / PI, rm.roll() / c.ay * G0 * 180 / PI));
  }
  {
    VehicleParams p = offroader();
    Cornering open = holdCircle(openDiffs(p), 50, 4, ASPHALT, 16), tight = holdCircle(p, 50, 4, ASPHALT, 16);
    r.yes("offroader: its limited-slip differentials make it push in a slow corner", tight.steer > 1.03 * open.steer,
          fmt("steer %.2f deg with them, %.2f deg with open ones", tight.steer * 180 / PI, open.steer * 180 / PI));
  }
  for (auto make : {hatchback, sedan, offroader}) {
    // Hold 80 km/h and wind the steering on slowly (the slowly-increasing-steer test) until
    // the tyres have no more to give.
    VehicleParams p = make();
    Vehicle v(p);
    Plane flat;
    v.reset(0, 0, 0, flat, 80 / KMH);
    SpeedHold pedals;
    double best = 0, smooth = 0;
    for (int i = 0; i < int(30 / v.fid.dt) && std::abs(v.s.sideslip) < 0.25; ++i) {
      Controls u;
      pedals.drive(u, v.s.speed, 80 / KMH, v.fid.dt);
      u.steer = 0.008 * v.s.time / p.maxSteer;  // 0.46 degrees a second at the road wheels
      v.step(u, flat, Environment{});
      smooth += (v.s.accel.y - smooth) * v.fid.dt / 0.3;
      best = std::max(best, smooth);
    }
    r.between((p.name + ": most lateral acceleration, as a share of mu g").c_str(), best / (p.tire[0].gripY * G0), 0.85, 1.0, "");
    r.note(fmt("%.2f g; the shortfall is weight moving onto the outer tyres (load sensitivity)", best / G0));
  }
}

// ---------------------------------------------------------------- 8. hills

double climbLimit(const VehicleParams& p, const Grip& g, bool allWheels) {  // tan of the steepest grade it can pull up
  const double W = p.mass * G0, L = p.wheelbase, a = (1 - p.frontWeight) * L, h = p.cgHeight;
  double lo = 0, hi = 1.2;
  for (int i = 0; i < 60; ++i) {
    double th = 0.5 * (lo + hi);
    double Nf = W * (std::cos(th) * (L - a) - std::sin(th) * h) / L, Nr = W * std::cos(th) - Nf;
    double pull;
    if (allWheels) pull = peakMu(p.tire[0], g, Nf / 2) * Nf + peakMu(p.tire[1], g, Nr / 2) * Nr;
    else if (p.powertrain.drive == Drive::FWD) pull = peakMu(p.tire[0], g, Nf / 2) * Nf - g.rollRes * Nr;
    else pull = peakMu(p.tire[1], g, Nr / 2) * Nr - g.rollRes * Nf;
    (pull > W * std::sin(th) ? lo : hi) = th;
  }
  return std::tan(0.5 * (lo + hi));
}

bool climbs(VehicleParams p, int surface, double grade) {
  p.tcs = true;
  Vehicle v(p);
  Plane hill;
  hill.gx = grade, hill.surface = surface;
  v.reset(0, 0, 0, hill, 3);
  Controls u;
  u.throttle = 0.8;
  v.advance(u, hill, Environment{}, 25);
  return v.s.speed > 1.5 && v.s.pos.x > 40;
}

void hills(Report& r) {
  r.section("8. Hill climbing on packed snow: the steepest grade the driven wheels can pull up");
  Grip snow = gripOf(SNOW_PACKED, 0, Environment{});
  for (auto make : {hatchback, sedan, offroader}) {
    VehicleParams p = make();
    bool awd = p.powertrain.drive == Drive::AWD;
    if (awd) p.powertrain.centreDiff = p.powertrain.frontDiff = p.powertrain.rearDiff = Diff::Locked;
    double limit = climbLimit(p, snow, awd);
    const char* kind = awd ? "four-wheel drive, locked" : p.powertrain.drive == Drive::FWD ? "front-wheel drive" : "rear-wheel drive";
    r.yes(fmt("%s (%s): climbs 90%% of the predicted limit", p.name.c_str(), kind).c_str(), climbs(p, SNOW_PACKED, 0.90 * limit),
          fmt("limit %.1f%% grade (%.1f deg)", 100 * limit, std::atan(limit) * 180 / PI));
    r.yes("  ...and cannot climb 110% of it", !climbs(p, SNOW_PACKED, 1.10 * limit));
  }
  {
    // Rolling down a 5 degree hill in neutral: a = g (sin - f cos) on mass + wheel inertia.
    VehicleParams p = sedan();
    Vehicle v(p);
    Plane hill;
    hill.gx = -std::tan(5 * PI / 180);
    v.reset(0, 0, 0, hill);
    Controls u;
    u.selector = 0;
    v.advance(u, hill, Environment{}, 1.0);
    double v0 = v.s.speed;
    v.advance(u, hill, Environment{}, 1.5);
    double R = rollingRadius(p, 0), meff = p.mass + (2 * p.wheelInertia[0] + 2 * p.wheelInertia[1]) / (R * R);
    r.near("sedan in neutral rolling down 5 degrees: g (sin - f cos)", (v.s.speed - v0) / 1.5,
           p.mass * G0 * (std::sin(5 * PI / 180) - 0.012 * std::cos(5 * PI / 180)) / meff, 0.03, "m/s2");
  }
  {
    // A banked sheet with (almost) no friction: the car slides down the bank at g sin(bank).
    VehicleParams p = sedan();
    p.tire[0].gripX = p.tire[0].gripY = p.tire[1].gripX = p.tire[1].gripY = 1e-4;
    Vehicle v(p);
    Plane bank;
    bank.gy = std::tan(8 * PI / 180);
    v.reset(0, 0, 0, bank);
    Controls u;
    u.selector = 0;
    v.advance(u, bank, Environment{}, 0.5);
    double v0 = v.s.vel.y;
    v.advance(u, bank, Environment{}, 1.0);
    r.near("frictionless 8 degree bank: slides sideways at g sin cos (level part)", -(v.s.vel.y - v0),
           G0 * std::sin(8 * PI / 180) * std::cos(8 * PI / 180), 0.01, "m/s2");
  }
}

// ---------------------------------------------------------------- 9. mud, gravel, sand

void softGround(Report& r) {
  r.section("9. Mud and gravel: traction, sinkage and resistance");
  Environment env;
  {
    // Four-wheel drive, everything locked, low range, on gravel: it accelerates at what
    // the tyres can hold.
    VehicleParams p = offroader();
    p.powertrain.centreDiff = p.powertrain.frontDiff = p.powertrain.rearDiff = Diff::Locked;
    Vehicle v(p);
    Plane gravel;
    gravel.surface = GRAVEL;
    v.reset(0, 0, 0, gravel);
    Controls u;
    u.throttle = 1, u.lowRange = true;
    v.advance(u, gravel, env, 0.4);
    double v0 = v.s.speed;
    v.advance(u, gravel, env, 0.6);
    Grip g = gripOf(GRAVEL, 0, env);
    double mu = peakMu(p.tire[0], g, p.mass * G0 / 4);
    r.near("offroader on gravel, locked 4x4: acceleration = mu g", (v.s.speed - v0) / 0.6, mu * G0, 0.06, "m/s2");
    r.note(fmt("gravel 0.60 x tyre 0.92 x all-terrain tread 1.14 = mu %.2f", mu));
  }
  {
    // Coasting through mud in neutral: the car slows by the sum of what each wheel's rut costs.
    VehicleParams p = offroader();
    Vehicle v(p);
    Plane mud;
    mud.surface = MUD;
    v.reset(0, 0, 0, mud, 7);
    Controls u;
    u.selector = 0;
    v.advance(u, mud, env, 0.5);
    double v0 = v.s.speed;
    v.advance(u, mud, env, 0.6);
    double vm = 0.5 * (v0 + v.s.speed), resist = 0.5 * 1.225 * p.dragArea * vm * vm, sinkF = 0;
    Grip g = gripOf(MUD, 0, env);
    for (int i = 0; i < 4; ++i) {
      double load = p.mass * G0 * (i < 2 ? p.frontWeight : 1 - p.frontWeight) / 2, z, rc;
      bekker(p.tire[i / 2], g, load, z, rc);
      resist += (i < 2 ? rc : 0.5 * rc) + rollResAt(g.rollRes, vm) * load;
      if (i == 0) sinkF = z;
    }
    double R = rollingRadius(p, 0), meff = p.mass + 4 * p.wheelInertia[0] / (R * R);
    r.near("offroader coasting in mud: deceleration = sum of rut resistances / m", (v0 - v.s.speed) / 0.6, resist / meff, 0.06, "m/s2");
    r.near("  front wheels have sunk (Bekker)", v.s.wheel[FL].sink, sinkF, 0.05, "m");
  }
  {
    // A 6% climb in mud. Who gets up? Work it out from the formulas (Mohr-Coulomb pull at
    // the driven wheels, less rut and rolling resistance, less the slope), then try it.
    const double grade = 0.06;
    auto net = [&](const VehicleParams& p, bool allDriven) {
      Grip g = gripOf(MUD, 0, env);
      double pull = 0, resist = 0;
      for (int i = 0; i < 4; ++i) {
        double load = p.mass * G0 * (i < 2 ? p.frontWeight : 1 - p.frontWeight) / 2, z, rc;
        bekker(p.tire[i / 2], g, load, z, rc);
        resist += i < 2 ? rc : 0.5 * rc;  // the rear wheels follow in the fronts' ruts
        bool driven = allDriven || (p.powertrain.drive == Drive::FWD ? i < 2 : i >= 2);
        // A driven wheel's rolling resistance is paid by drive torque, not out of its grip.
        if (driven) pull += peakMu(p.tire[i / 2], g, load) * load;
        else resist += g.rollRes * load;
      }
      return (pull - resist) / (p.mass * G0) - grade / std::sqrt(1 + grade * grade);
    };
    auto drive = [&](const VehicleParams& p, bool low) {
      Vehicle v(p);
      Plane mud;
      mud.surface = MUD, mud.gx = grade;
      v.reset(0, 0, 0, mud);
      Controls u;
      u.throttle = 0.7, u.lowRange = low;
      v.advance(u, mud, env, 10);
      return v.s.pos.x;
    };
    VehicleParams road = hatchback(), four = offroader();
    road.tcs = true;
    four.powertrain.centreDiff = four.powertrain.frontDiff = four.powertrain.rearDiff = Diff::Locked;
    double a = net(road, false), b = net(four, true), xa = drive(road, false), xb = drive(four, true);
    r.yes("hatchback on road tyres, 6% muddy climb: predicted stuck, and it is", a < 0 && xa < 2,
          fmt("net pull %+.3f of its weight, moved %.1f m in 10 s", a, xa));
    r.yes("offroader, locked, low range: predicted to pull through, and it does", b > 0 && xb > 10,
          fmt("net pull %+.3f of its weight, moved %.1f m in 10 s", b, xb));
  }
}

// ---------------------------------------------------------------- 10. obstacle avoidance

// A 3 m sidestep in 13.5 m, 11 m held, and back in 12.5 m: the lengths of ISO 3888-2's
// obstacle-avoidance track without its cones. The pass mark here is keeping the middle of
// the front axle within half a metre of this line, and not spinning.
double laneChange(double x) {
  auto blend = [](double u) { return 0.5 * (1 - std::cos(PI * clampd(u, 0, 1))); };
  return x < 25.5 ? 3.0 * blend((x - 12) / 13.5) : 3.0 * (1 - blend((x - 36.5) / 12.5));
}
const double LANE_CURVATURE = 1.5 * (PI / 12.5) * (PI / 12.5);  // 1/m at the line's tightest, on the way back

struct Swerve {
  bool clean;
  double worst, peak;
};
Swerve swerve(const VehicleParams& p, int surface, const Environment& env, double speed) {
  Vehicle v(p);
  Plane ground;
  ground.surface = surface;
  v.reset(-25, 0, 0, ground, speed);
  SpeedHold pedals;
  Swerve s{true, 0, 0};
  double smooth = 0;
  for (int i = 0; i < int(150 / v.fid.dt) && v.s.pos.x < 80 && std::abs(v.s.pos.y) < 12; ++i) {
    Controls u;
    pedals.drive(u, v.s.speed, speed, v.fid.dt);
    u.steer = follow(v, laneChange);
    v.step(u, ground, env);
    if (v.s.pos.x > 0) {
      Vec3 front = frontAxle(v);
      s.worst = std::max(s.worst, std::abs(front.y - laneChange(front.x)));
      smooth += (v.s.accel.y - smooth) * v.fid.dt / 0.15;
      s.peak = std::max(s.peak, std::abs(smooth));
      if (std::abs(v.s.sideslip) > 0.35 || v.s.rolledOver) s.clean = false;
    }
  }
  s.clean = s.clean && s.worst < 0.5 && v.s.pos.x >= 80;
  return s;
}

void avoidance(Report& r) {
  r.section("10. Obstacle avoidance: a double lane change, 3 m sideways in 13.5 m and back");
  struct Case {
    const char* name;
    int surface;
    double wet, mu;
  } cases[] = {{"dry asphalt", ASPHALT, 0, 1.0}, {"wet asphalt", ASPHALT, 1, 0.70}, {"packed snow", SNOW_PACKED, 0, 0.30}, {"ice", ICE, 0, 0.10}};
  VehicleParams p = sedan();
  double best[4];
  for (int k = 0; k < 4; ++k) {
    Environment env;
    env.wetness = cases[k].wet;
    // The speed at which following the line exactly would take all the grip there is.
    double mu = cases[k].mu * p.tire[0].gripY, ideal = std::sqrt(mu * G0 / LANE_CURVATURE), peak = 0;
    best[k] = 0;
    for (double kmh = std::floor(0.6 * ideal * KMH); kmh <= 120; kmh += 1) {
      Swerve s = swerve(p, cases[k].surface, env, kmh / KMH);
      if (!s.clean) break;
      best[k] = kmh, peak = s.peak;
    }
    r.between(fmt("sedan, %s: fastest clean pass / sqrt(mu g / curvature)", cases[k].name).c_str(), best[k] / KMH / ideal, 0.85, 1.35, "");
    r.note(fmt("%.0f km/h, pulling %.2f g sideways (the surface allows %.2f g)", best[k], peak / G0, mu));
  }
  r.yes("fastest clean pass falls with grip: dry > wet > snow > ice", best[0] > best[1] && best[1] > best[2] && best[2] > best[3],
        fmt("%.0f > %.0f > %.0f > %.0f km/h", best[0], best[1], best[2], best[3]));
  r.near("speed on ice / speed on dry asphalt = sqrt of the friction ratio", best[3] / best[0], std::sqrt(0.10), 0.15, "");
}

// ---------------------------------------------------------------- 11. rollover

double tiltTable(VehicleParams p) {  // tan of the table angle at which the uphill wheels leave it
  p.tire[0].gripX = p.tire[0].gripY = p.tire[1].gripX = p.tire[1].gripY = 6;  // the table's trip rail: no sliding
  Vehicle v(p);
  Plane table;
  double deg = 20;
  table.gy = std::tan(deg * PI / 180);
  v.reset(0, 0, 0, table);
  Controls u;
  u.brake = 1, u.handbrake = 1;
  v.advance(u, table, Environment{}, 3);
  while (deg < 70) {
    deg += 0.5 * v.fid.dt;  // half a degree a second
    table.gy = std::tan(deg * PI / 180);
    v.step(u, table, Environment{});
    if (!v.s.wheel[FL].contact && !v.s.wheel[RL].contact) break;
  }
  return table.gy;
}

void rollover(Report& r) {
  r.section("11. Rollover: the tilt table and the static stability factor, track / (2 x height)");
  for (auto make : {sedan, offroader}) {
    VehicleParams p = make();
    double ssf = 0.5 * (p.track[0] + p.track[1]) / (2 * p.cgHeight);
    VehicleParams rigid = p;  // springs and tyres 40 times stiffer, 2 mm of travel: a rigid block
    rigid.stopRate *= 40;
    for (int a = 0; a < 2; ++a) {
      rigid.spring[a] *= 40, rigid.tire[a].rate *= 40, rigid.bump[a] *= 6, rigid.rebound[a] *= 6;
      rigid.travelBump[a] = rigid.travelDroop[a] = 0.002;
    }
    r.near((p.name + ": tilt-table ratio with rigid suspension = track / 2h").c_str(), tiltTable(rigid), ssf, 0.01, "");
    r.between("  on its real springs and tyres it leans, and tips earlier: share of that", tiltTable(p) / ssf, 0.82, 0.97, "");
  }
  // A violent swerve at 90 km/h. A car rolls only if its tyres grip harder than its
  // stability factor; otherwise it slides.
  auto fishhook = [](VehicleParams p, double& maxRoll) {
    Vehicle v(p);
    Plane flat;
    v.reset(0, 0, 0, flat, 25);
    maxRoll = 0;
    for (int i = 0; i < int(6 / v.fid.dt) && !v.s.rolledOver; ++i) {
      Controls u;
      u.steer = v.s.time < 0.5 ? 0 : v.s.time < 1.6 ? 0.45 : -0.6;  // out, then hard back
      v.step(u, flat, Environment{});
      maxRoll = std::max(maxRoll, std::abs(v.s.roll));
    }
    return v.s.rolledOver;
  };
  double roll;
  VehicleParams s = sedan(), o = offroader(), sticky = offroader();
  sticky.tire[0].gripY = sticky.tire[1].gripY = 1.45, sticky.tire[0].gripX = sticky.tire[1].gripX = 1.45;
  bool a = fishhook(s, roll);
  r.yes("sedan (factor 1.53, grip 1.05): fishhook at 90 km/h slides, stays upright", !a && roll < 0.2, fmt("most roll %.1f deg", roll * 180 / PI));
  bool b = fishhook(o, roll);
  r.yes("offroader (factor 1.08, grip 0.90): slides, stays upright", !b, fmt("most roll %.1f deg", roll * 180 / PI));
  bool c = fishhook(sticky, roll);
  r.yes("offroader on tyres gripping 1.45, above its factor: goes over", c, fmt("most roll %.1f deg", roll * 180 / PI));
}

// ---------------------------------------------------------------- 12. understeer and oversteer

void recovery(Report& r) {
  r.section("12. Understeer and oversteer: getting in, and getting back");
  Plane flat;
  Environment env;
  {
    // Front-wheel drive, too fast into a 40 m circle: the front tyres give up first and the
    // car runs wide. Lifting off slows it and the line comes back.
    Vehicle v(hatchback());
    v.reset(0, 0, 0, flat, 14);
    CircleHold wheel(40, 3.0);
    SpeedHold pedals;
    double wide = 0, front = 0, rear = 0, tWide = -1, tBack = -1, slideMax = 0;
    for (int i = 0; i < int(40 / v.fid.dt); ++i) {
      Controls u;
      wheel.drive(u, v, v.fid.dt);
      if (tWide < 0) pedals.drive(u, v.s.speed, 14 + 0.7 * v.s.time, v.fid.dt);
      v.step(u, flat, env);
      double e = wheel.error(v);
      if (tWide < 0 && e > 2.5) {
        tWide = v.s.time, wide = v.s.speed;
        front = std::abs(v.s.wheel[FL].slipAngle + v.s.wheel[FR].slipAngle) / 2;
        rear = std::abs(v.s.wheel[RL].slipAngle + v.s.wheel[RR].slipAngle) / 2;
      }
      if (tWide > 0) slideMax = std::max(slideMax, std::abs(v.s.sideslip));
      if (tWide > 0 && tBack < 0 && std::abs(e) < 0.5) tBack = v.s.time;
    }
    r.yes("hatchback runs wide at the limit with the front tyres slipping more", tWide > 0 && front > rear + 0.035,
          fmt("at %.0f km/h: front %.1f deg, rear %.1f deg", wide * KMH, front * 180 / PI, rear * 180 / PI));
    r.yes("  lifting off brings it back onto the circle", tBack > 0 && tBack - tWide < 8 && slideMax < 0.3,
          fmt("back within 0.5 m after %.1f s", tBack - tWide));
  }
  {
    // Rear-wheel drive, settled on a 40 m circle at 54 km/h, then full throttle with the
    // wheel held: the rear tyres spend their grip on thrust and the tail steps out. The
    // driver notices at 11 degrees of sideslip and either catches it or doesn't.
    struct Slide {
      double tOut = -1, worst = 0, after = 0, rearMinusFront = 0;
    };
    auto run = [&](bool recover) {
      VehicleParams p = sedan();
      p.tcs = false;
      Vehicle v(p);
      v.reset(0, 0, 0, flat, 15);
      CircleHold wheel(40);
      SpeedHold pedals;
      Slide s;
      double held = 0;
      for (int i = 0; i < int(20 / v.fid.dt); ++i) {
        Controls u;
        double t = v.s.time;
        if (t < 8) {
          wheel.drive(u, v, v.fid.dt), pedals.drive(u, v.s.speed, 15, v.fid.dt), held = u.steer;
        } else if (s.tOut > 0 && recover) {
          // Off the throttle, and point the front wheels the way the car is actually going.
          Vec3 vb = rotInv(v.s.q, v.s.vel);
          u.steer = clampd(std::atan2(vb.y + v.mount[FL].x * v.s.omega.z, std::max(vb.x, 1.0)) / v.p.maxSteer, -1, 1);
        } else {
          u.throttle = 1, u.steer = held;
        }
        v.step(u, flat, env);
        if (t > 8 && s.tOut < 0) {
          s.rearMinusFront = std::max(s.rearMinusFront, std::abs(v.s.wheel[RL].slipAngle + v.s.wheel[RR].slipAngle) / 2 -
                                                            std::abs(v.s.wheel[FL].slipAngle + v.s.wheel[FR].slipAngle) / 2);
          if (std::abs(v.s.sideslip) > 0.2) s.tOut = t;
        }
        if (t > 8) s.worst = std::max(s.worst, std::abs(v.s.sideslip));
      }
      s.after = std::abs(v.s.sideslip);
      return s;
    };
    Slide caught = run(true), spun = run(false);
    r.yes("sedan, traction control off: full throttle mid-corner swings the tail out",
          caught.tOut > 0 && caught.tOut < 12 && caught.rearMinusFront > 0.035,
          fmt("11 deg of sideslip %.1f s after flooring it, rear slipping %.0f deg more than front", caught.tOut - 8,
              caught.rearMinusFront * 180 / PI));
    r.yes("  lifting and steering into the slide catches it", caught.after < 0.05 && caught.worst < 0.7,
          fmt("sideslip peaks at %.0f deg and comes back to %.1f deg", caught.worst * 180 / PI, caught.after * 180 / PI));
    r.yes("  holding the throttle and the wheel instead spins the car", spun.worst > 0.8, fmt("sideslip reaches %.0f deg", spun.worst * 180 / PI));
    // With traction control on, the same thing done to the same car.
    VehicleParams p = sedan();
    Vehicle v(p);
    v.reset(0, 0, 0, flat, 15);
    CircleHold wheel(40);
    SpeedHold pedals;
    double worst = 0, held = 0;
    for (int i = 0; i < int(14 / v.fid.dt); ++i) {
      Controls u;
      if (v.s.time < 8) wheel.drive(u, v, v.fid.dt), pedals.drive(u, v.s.speed, 15, v.fid.dt), held = u.steer;
      else u.throttle = 1, u.steer = held, worst = std::max(worst, std::abs(v.s.sideslip));
      v.step(u, flat, env);
    }
    r.yes("  with traction control on, flooring it does not spin the car", worst < 0.2, fmt("most sideslip %.1f deg", worst * 180 / PI));
  }
}

// ---------------------------------------------------------------- 13. wind, repeatability

void windAndRepeat(Report& r) {
  r.section("13. Crosswind, and the same run twice");
  VehicleParams p = sedan();
  Plane flat;
  Environment env;
  {
    Vehicle v(p);
    v.reset(0, 0, 0, flat, 30);
    Controls u;
    SpeedHold pedals;
    auto line = [](double) { return 0.0; };
    for (int i = 0; i < 3000; ++i) pedals.drive(u, v.s.speed, 30, v.fid.dt), u.steer = follow(v, line), v.step(u, flat, env);
    env.wind = {0, -15, 0};  // a 54 km/h wind from the left
    double q = 0.5 * env.airDensity * std::hypot(v.s.speed, 15.0), side = q * p.sideArea * 15;
    v.step(u, flat, env);
    r.near("gust from the left: first sideways acceleration = side force / mass", -v.s.accel.y, side / p.mass, 0.06, "m/s2");
    double tyres = 0;
    for (int i = 0; i < 6000; ++i) {
      pedals.drive(u, v.s.speed, 30, v.fid.dt), u.steer = follow(v, line), v.step(u, flat, env);
      if (i >= 5000) {
        Vec3 left = rot(v.s.q, {0, 1, 0});
        for (auto& w : v.s.wheel) {
          Vec3 f = rot(v.s.q, {std::cos(w.steer), std::sin(w.steer), 0});
          tyres += (w.fx * f.y + w.fy * (left.y * std::cos(w.steer) - left.x * std::sin(w.steer) * 0 + 0)) / 1000;
        }
      }
    }
    r.near("held straight against it: the tyres carry the side force", tyres, side, 0.06, "N");
    r.yes("  ...with the wheel turned into the wind", v.s.steer > 0.001, fmt("%.2f deg", v.s.steer * 180 / PI));
  }
  {
    FnTerrain rough;
    rough.height = [](double x, double y) { return 0.05 * std::sin(0.7 * x) * std::cos(0.5 * y); };
    rough.surface = [](double x, double) { return x > 40 ? int(GRAVEL) : int(DIRT); };
    auto drive = [&](Vehicle& v, int from, int to) {
      for (int i = from; i < to; ++i) {
        Controls u;
        u.throttle = 0.6, u.steer = 0.2 * std::sin(i * 0.002);
        v.step(u, rough, Environment{});
      }
    };
    auto same = [](const VehicleState& a, const VehicleState& b) {
      bool ok = a.pos.x == b.pos.x && a.pos.y == b.pos.y && a.pos.z == b.pos.z && a.q.w == b.q.w && a.q.x == b.q.x &&
                a.vel.x == b.vel.x && a.omega.z == b.omega.z && a.pt.engineW == b.pt.engineW && a.pt.gear == b.pt.gear;
      for (int i = 0; i < 4; ++i) ok = ok && a.wheel[i].spin == b.wheel[i].spin && a.wheel[i].travel == b.wheel[i].travel;
      return ok;
    };
    Vehicle a(offroader()), b(offroader());
    a.reset(0, 0, 0.2, rough), b.reset(0, 0, 0.2, rough);
    drive(a, 0, 8000), drive(b, 0, 8000);
    r.yes("two identical runs end in bit-identical states", same(a.s, b.s), fmt("x = %.6f m after 8 s", a.s.pos.x));
    // A checkpoint is a copy of the state: stop at 4 s, carry on in another Vehicle.
    Vehicle first(offroader()), second(offroader());
    first.reset(0, 0, 0.2, rough), second.reset(30, -5, 1.0, rough);
    drive(first, 0, 4000);
    second.s = first.s;
    drive(second, 4000, 8000);
    r.yes("a run stopped at 4 s and resumed from a copy of its state ends in the same place", same(a.s, second.s),
          fmt("x = %.6f m", second.s.pos.x));
  }
}

}  // namespace

int runPhysicsTest(const char* only) {
  Report r;
  struct Suite {
    const char* name;
    void (*run)(Report&);
  } suites[] = {{"statics", statics},           {"tyres", tyres},         {"suspension", suspension}, {"braking", braking},
                {"acceleration", acceleration}, {"powertrain", powertrain}, {"cornering", cornering},   {"hills", hills},
                {"soft", softGround},           {"avoidance", avoidance}, {"rollover", rollover},     {"recovery", recovery},
                {"wind", windAndRepeat}};
  auto t0 = std::chrono::steady_clock::now();
  for (auto& s : suites)
    if (!only || !*only || std::strstr(s.name, only)) s.run(r);
  double sec = std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count();
  std::printf("\n%d passed, %d failed (%.1f s)\n", r.pass, r.fail, sec);
  return r.fail ? 1 : 0;
}

// `fsdsim physics-bench`: how fast the physics runs, alone and with one car per thread.
int runPhysicsBench(int threads) {
  if (threads <= 0) threads = std::max(1u, std::thread::hardware_concurrency());
  // One car driving a figure of eight over rolling gravel for `seconds`, returning where it ends.
  auto drive = [](int level, double seconds, bool rough) {
    Vehicle v(offroader(), fidelity(level));
    FnTerrain hills;
    if (rough) {
      hills.height = [](double x, double y) { return 0.25 * std::sin(0.11 * x) * std::cos(0.09 * y) + 0.03 * std::sin(0.9 * x + 0.7 * y); };
      hills.surface = [](double x, double) { return std::fmod(std::abs(x), 60.0) < 30 ? int(GRAVEL) : int(DIRT); };
    }
    Plane flat;
    const Terrain& ground = rough ? static_cast<const Terrain&>(hills) : flat;
    v.reset(0, 0, 0, ground, 8);
    Environment env;
    SpeedHold pedals;
    for (int i = 0, n = int(seconds / v.fid.dt); i < n; ++i) {
      Controls u;
      pedals.drive(u, v.s.speed, 12, v.fid.dt);
      u.steer = 0.25 * std::sin(0.4 * v.s.time);
      v.step(u, ground, env);
    }
    return v.s.pos;
  };
  auto clock = [] { return std::chrono::duration<double>(std::chrono::steady_clock::now().time_since_epoch()).count(); };
  std::printf("One car (the offroader, 12 m/s, weaving):\n");
  std::printf("  %-34s %12s %14s %12s\n", "fidelity", "steps/s", "x real time", "us per step");
  for (int rough = 0; rough < 2; ++rough)
    for (int level = 0; level < 3; ++level) {
      Fidelity f = fidelity(level);
      const double seconds = 20;
      double t0 = clock();
      drive(level, seconds, rough);
      double wall = clock() - t0, steps = seconds / f.dt;
      std::printf("  %d: dt %.1f ms, %d contact points, %-6s %12.0f %14.0f %12.2f\n", level, f.dt * 1000, f.contactSamples,
                  rough ? "hills" : "flat", steps / wall, seconds / wall, 1e6 * wall / steps);
    }
  std::printf("\n%d cars, one per thread (fidelity 1, hills):\n", threads);
  const double seconds = 20;
  std::vector<Vec3> ends(threads);
  std::vector<std::thread> pool;
  double t0 = clock();
  for (int k = 0; k < threads; ++k) pool.emplace_back([&, k] { ends[k] = drive(1, seconds, true); });
  for (auto& t : pool) t.join();
  double wall = clock() - t0;
  bool same = true;
  for (int k = 1; k < threads; ++k) same = same && ends[k].x == ends[0].x && ends[k].y == ends[0].y && ends[k].z == ends[0].z;
  std::printf("  %.0f car-seconds per second of wall clock (%.0f steps/s in all)\n", threads * seconds / wall, threads * seconds / 0.001 / wall);
  std::printf("  every thread ended at the same place, to the last bit: %s\n", same ? "yes" : "NO");
  return same ? 0 : 1;
}

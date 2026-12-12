// Physics modes: physics-run (a scripted drive printed as a table, for looking at the model).
#include <cstdio>
#include <string>
#include "../dyn/vehicle.hpp"

using namespace dyn;

int runPhysicsRun(const char* car, const char* script, float seconds, int level) {
  VehicleParams p;
  if (!presetByName(car, p)) {
    std::printf("no car called %s (hatchback, sedan, electric, offroader)\n", car);
    return 1;
  }
  Vehicle v(p, fidelity(level));
  Plane ground;
  Environment env;
  std::string what = script;
  std::printf("%s, %s, dt %.1f ms\n", p.name.c_str(), script, v.fid.dt * 1000);
  std::printf("%6s %7s %7s %5s %4s %7s %7s %7s %7s %6s %6s %6s %6s  %s\n", "t", "x", "km/h", "rpm", "gear", "ax", "ay",
              "pitch", "roll", "FzFL", "FzFR", "FzRL", "FzRR", "slip FL FR RL RR");
  int steps = int(seconds / v.fid.dt), every = std::max(1, int(0.25 / v.fid.dt));
  for (int i = 0; i <= steps; ++i) {
    double t = i * v.fid.dt;
    Controls u;
    if (what == "launch") u.throttle = t > 1 ? 1 : 0;
    if (what == "brake") u.throttle = t < 8 ? 1 : 0, u.brake = t >= 8 ? 1 : 0;
    if (what == "steer") u.throttle = 0.3, u.steer = t > 6 ? 0.15 : 0;
    if (what == "rest") u.brake = 0;
    if (i % every == 0) {
      const VehicleState& s = v.s;
      std::printf("%6.2f %7.2f %7.2f %5.0f %4d %7.2f %7.2f %7.2f %7.2f %6.0f %6.0f %6.0f %6.0f  %5.2f %5.2f %5.2f %5.2f\n",
                  t, s.pos.x, s.speed * 3.6, v.rpm(), s.pt.gear, s.accel.x, s.accel.y, s.pitch * 180 / PI,
                  s.roll * 180 / PI, s.wheel[0].load, s.wheel[1].load, s.wheel[2].load, s.wheel[3].load,
                  s.wheel[0].slipRatio, s.wheel[1].slipRatio, s.wheel[2].slipRatio, s.wheel[3].slipRatio);
    }
    v.step(u, ground, env);
  }
  return 0;
}

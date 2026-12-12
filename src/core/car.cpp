#include "car.hpp"

void stepCar(Car& c, Cmd cmd, float dt) {
  using namespace spec;
  float ds = std::clamp(cmd.steer - c.steer, -STEER_RATE * dt, STEER_RATE * dt);
  c.steer = std::clamp(c.steer + ds, -MAX_STEER, MAX_STEER);
  c.v = std::max(0.f, c.v + std::clamp(cmd.accel, -8.f, 3.f) * dt);
  float k = std::tan(c.steer) / L;                  // curvature the wheels ask for
  float kMax = A_GRIP / std::max(c.v * c.v, 1e-3f);  // curvature the tyres allow
  k = std::clamp(k, -kMax, kMax);                    // beyond it, the car runs wide
  c.yaw = wrapAngle(c.yaw + c.v * k * dt);
  c.x += c.v * std::cos(c.yaw) * dt;
  c.y += c.v * std::sin(c.yaw) * dt;
}

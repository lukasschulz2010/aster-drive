#pragma once
#include "math.hpp"

// Step 4: your car is a kinematic bicycle with a steering-rate limit and a grip limit.
namespace spec {
constexpr float L = 2.875f;           // Model 3 wheelbase, m
constexpr float MAX_STEER = 0.62f;    // ~35 deg at the wheels
constexpr float STEER_RATE = 0.7f;    // rad/s at the wheels
constexpr float A_GRIP = 7.5f;        // m/s^2 sideways: 30 mph -> ~24 m tightest radius
constexpr float FRONT_OVERHANG = 0.85f, REAR_OVERHANG = 0.97f;
constexpr float LENGTH = L + FRONT_OVERHANG + REAR_OVERHANG;
constexpr float HALF_L = LENGTH / 2, HALF_W = 0.925f;
constexpr float CENTER_OFFSET = HALF_L - REAR_OVERHANG;  // rear axle -> middle of the car
constexpr float FRONT_OFFSET = L + FRONT_OVERHANG;       // rear axle -> front bumper
}  // namespace spec

struct Car {
  float x = 0, y = 0, yaw = 0, v = 0, steer = 0;  // (x, y) is the rear axle
};

struct Cmd {
  float steer = 0;  // wheel angle the driver asks for, rad (left positive)
  float accel = 0;  // m/s^2, negative brakes
};

void stepCar(Car& c, Cmd cmd, float dt);

inline Vec2 carPos(const Car& c) { return {c.x, c.y}; }
inline Vec2 carCentre(const Car& c) { return carPos(c) + dirOf(c.yaw) * spec::CENTER_OFFSET; }

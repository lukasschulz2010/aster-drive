#pragma once
#include "course_render.hpp"
#include <array>
struct World;
#include <vector>

namespace studio {
// Wheel speeds are linear tread speeds, in m/s. Integrate only on simulation steps.
struct Wheels {
  std::array<float, 4> spin{};
  void advance(float dt, const Telemetry* telemetry, float speed);
};
struct Pose {
  Vector3 centre;
  float yaw, pitch, roll;
};
Pose pose(const DynCarBox& dyn);
Camera3D tracking(const CourseWorld& world, float angle, float distance, float height, float lead, float fov);
struct Vertex { Vector3 p; Color color; };
struct Batch {
  std::vector<Vertex> points;
  void car(Pose pose, Vector3 eye, const Wheels& wheels, const Telemetry* t, float steer, float daylight, unsigned paint = 0xF9480F);
  void draw() const;
};
struct Frame {
  int width = 0, height = 0;
  std::vector<Color> pixels;
  std::vector<float> depth;
  Batch vehicle, traffic;
  void render(int width, int height, const CourseWorld& w, const CourseScene& scene,
              const Camera3D& camera, const Wheels& wheels, bool ego, const World* town=nullptr);
};
}  // namespace studio

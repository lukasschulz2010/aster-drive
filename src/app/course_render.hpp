#pragma once
// A course drawn with raylib: for the course viewer and for the network's cameras.
#include <vector>
#include "course_drive.hpp"
#include "render.hpp"

// A course point (x east, y north, z up) in raylib's frame (y up, north is -z).
inline Vector3 at3(double x, double y, double z) { return {(float)x, (float)z, (float)-y}; }

// The meshes of one course in one weather (colours depend on it: wet, frozen, under snow).
struct CourseScene {
  std::vector<Mesh> ground, road;
  std::vector<BoundingBox> groundBox, roadBox;  // each mesh's bounds, 1 m to spare, to skip it out of view
  Material mat{};
  bool matLoaded = false;
  bool software = false;
  void build(const Course& c, const Weather& wx, bool cpuOnly = false);
  void unload();
  // Inside BeginMode3D: everything, lit and fogged for the weather where the car is, from `eye`.
  void draw(const CourseWorld& w, Vector3 eye, bool drawEgo);
};

// The windscreen camera on a course: fixed to the car's body, so it pitches and rolls with it.
Camera3D courseCamera(const CourseWorld& w, float fovy);
// Both cameras, exactly as CameraRig::capture does in the city: the stacked 64x64x3 image.
void captureCourse(CameraRig& rig, const CourseWorld& w, CourseScene& scene, uint8_t* out);

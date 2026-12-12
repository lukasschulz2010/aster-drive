#pragma once
#include "studio.hpp"
#include <algorithm>
#include <cmath>

namespace studio {
inline float sat(float x) { return std::clamp(x, 0.f, 1.f); }
inline float sq(float x) { return x*x; }
struct V {
  float x, y, z;
  V operator+(V b) const { return {x+b.x,y+b.y,z+b.z}; }
  V operator-(V b) const { return {x-b.x,y-b.y,z-b.z}; }
  V operator*(float k) const { return {x*k,y*k,z*k}; }
  float dot(V b) const { return x*b.x+y*b.y+z*b.z; }
  V cross(V b) const { return {y*b.z-z*b.y,z*b.x-x*b.z,x*b.y-y*b.x}; }
  V unit() const { return *this*(1/std::sqrt(std::max(1.e-9f,dot(*this)))); }
  Vector3 vec() const { return {x,y,z}; }
  Color rgb() const { return {(unsigned char)std::clamp(x,0.f,255.f),(unsigned char)std::clamp(y,0.f,255.f),
                              (unsigned char)std::clamp(z,0.f,255.f),255}; }
};
inline V v(Vector3 a) { return {a.x,a.y,a.z}; }
inline V rgb(Color c) { return {float(c.r),float(c.g),float(c.b)}; }
inline V mix(V a, V b, float t) { return a+(b-a)*sat(t); }
struct Basis {
  V x,y,z;
  V operator()(V p) const { return x*p.x+y*p.y+z*p.z; }
};
inline Basis rotation(float yaw, float pitch, float roll) {
  float a=cosf(yaw), b=sinf(yaw), c=cosf(pitch), d=sinf(pitch), e=cosf(roll), f=sinf(roll);
  V right{b,0,a}, up{-a*d,c,b*d};
  return {{a*c,d,-b*c},up*e+right*f,right*e-up*f};
}
}  // namespace studio

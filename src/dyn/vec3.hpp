#pragma once
// Small 3D maths for the vehicle physics: double precision, right-handed, z up.
// Body frame (ISO 8855): x forward, y left, z up. Yaw is counter-clockwise, as in the city.
#include <algorithm>
#include <cmath>

namespace dyn {

constexpr double PI = 3.14159265358979323846;
inline double sq(double x) { return x * x; }
inline double clampd(double x, double lo, double hi) { return x < lo ? lo : x > hi ? hi : x; }
inline double lerp(double a, double b, double t) { return a + (b - a) * t; }
inline double sgn(double x) { return x > 0 ? 1.0 : x < 0 ? -1.0 : 0.0; }

struct Vec3 {
  double x = 0, y = 0, z = 0;
};
inline Vec3 operator+(Vec3 a, Vec3 b) { return {a.x + b.x, a.y + b.y, a.z + b.z}; }
inline Vec3 operator-(Vec3 a, Vec3 b) { return {a.x - b.x, a.y - b.y, a.z - b.z}; }
inline Vec3 operator-(Vec3 a) { return {-a.x, -a.y, -a.z}; }
inline Vec3 operator*(Vec3 a, double k) { return {a.x * k, a.y * k, a.z * k}; }
inline Vec3 operator*(double k, Vec3 a) { return a * k; }
inline Vec3& operator+=(Vec3& a, Vec3 b) { return a = a + b; }
inline Vec3& operator-=(Vec3& a, Vec3 b) { return a = a - b; }
inline double dot(Vec3 a, Vec3 b) { return a.x * b.x + a.y * b.y + a.z * b.z; }
inline Vec3 cross(Vec3 a, Vec3 b) { return {a.y * b.z - a.z * b.y, a.z * b.x - a.x * b.z, a.x * b.y - a.y * b.x}; }
inline double norm(Vec3 a) { return std::sqrt(dot(a, a)); }
inline Vec3 unit(Vec3 a) {
  double n = norm(a);
  return n > 1e-12 ? a * (1 / n) : Vec3{0, 0, 1};
}

// Unit quaternion, body -> world.
struct Quat {
  double w = 1, x = 0, y = 0, z = 0;
};
inline Quat operator*(Quat a, Quat b) {
  return {a.w * b.w - a.x * b.x - a.y * b.y - a.z * b.z, a.w * b.x + a.x * b.w + a.y * b.z - a.z * b.y,
          a.w * b.y - a.x * b.z + a.y * b.w + a.z * b.x, a.w * b.z + a.x * b.y - a.y * b.x + a.z * b.w};
}
inline Quat normalized(Quat q) {
  double n = std::sqrt(q.w * q.w + q.x * q.x + q.y * q.y + q.z * q.z);
  return {q.w / n, q.x / n, q.y / n, q.z / n};
}
inline Vec3 rot(Quat q, Vec3 v) {  // body -> world
  Vec3 u{q.x, q.y, q.z}, t = 2.0 * cross(u, v);
  return v + q.w * t + cross(u, t);
}
inline Vec3 rotInv(Quat q, Vec3 v) { return rot(Quat{q.w, -q.x, -q.y, -q.z}, v); }  // world -> body
inline Quat axisAngle(Vec3 axis, double a) {
  Vec3 u = unit(axis) * std::sin(a / 2);
  return {std::cos(a / 2), u.x, u.y, u.z};
}
// q' = q + 1/2 q (0, w) dt, with w the angular velocity in the body frame.
inline Quat integrate(Quat q, Vec3 wBody, double dt) {
  Quat d = q * Quat{0, wBody.x, wBody.y, wBody.z};
  return normalized({q.w + 0.5 * d.w * dt, q.x + 0.5 * d.x * dt, q.y + 0.5 * d.y * dt, q.z + 0.5 * d.z * dt});
}
// Yaw (about z), then pitch (about y: positive is nose DOWN), then roll (about x: positive is
// right side down). Telemetry reports pitch nose-up positive, the way drivers talk.
inline void toYawPitchRoll(Quat q, double& yaw, double& pitch, double& roll) {
  yaw = std::atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z));
  pitch = std::asin(clampd(2 * (q.w * q.y - q.z * q.x), -1, 1));
  roll = std::atan2(2 * (q.w * q.x + q.y * q.z), 1 - 2 * (q.x * q.x + q.y * q.y));
}

struct Mat3 {
  double m[3][3] = {{0, 0, 0}, {0, 0, 0}, {0, 0, 0}};
};
inline Mat3 operator*(const Mat3& a, const Mat3& b) {
  Mat3 r;
  for (int i = 0; i < 3; ++i)
    for (int j = 0; j < 3; ++j)
      for (int k = 0; k < 3; ++k) r.m[i][j] += a.m[i][k] * b.m[k][j];
  return r;
}
inline Mat3 skew(Vec3 v) {  // skew(v) u = v x u
  Mat3 s;
  s.m[0][1] = -v.z, s.m[0][2] = v.y, s.m[1][0] = v.z, s.m[1][2] = -v.x, s.m[2][0] = -v.y, s.m[2][1] = v.x;
  return s;
}

// Solve A x = b for a small dense system, in place (partial pivoting). False if singular.
inline bool solve(double* A, double* b, int n) {
  for (int c = 0; c < n; ++c) {
    int p = c;
    for (int r = c + 1; r < n; ++r)
      if (std::abs(A[r * n + c]) > std::abs(A[p * n + c])) p = r;
    if (std::abs(A[p * n + c]) < 1e-12) return false;
    if (p != c) {
      for (int k = 0; k < n; ++k) std::swap(A[c * n + k], A[p * n + k]);
      std::swap(b[c], b[p]);
    }
    for (int r = c + 1; r < n; ++r) {
      double f = A[r * n + c] / A[c * n + c];
      for (int k = c; k < n; ++k) A[r * n + k] -= f * A[c * n + k];
      b[r] -= f * b[c];
    }
  }
  for (int r = n - 1; r >= 0; --r) {
    for (int k = r + 1; k < n; ++k) b[r] -= A[r * n + k] * b[k];
    b[r] /= A[r * n + r];
  }
  return true;
}

}  // namespace dyn

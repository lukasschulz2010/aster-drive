#pragma once
#include <algorithm>
#include <cmath>
#include <cstdint>

constexpr float PI_F = 3.14159265358979f;

// World frame: x east, y north, angles counter-clockwise from east.
struct Vec2 {
  float x = 0, y = 0;
};
inline Vec2 operator+(Vec2 a, Vec2 b) { return {a.x + b.x, a.y + b.y}; }
inline Vec2 operator-(Vec2 a, Vec2 b) { return {a.x - b.x, a.y - b.y}; }
inline Vec2 operator*(Vec2 a, float k) { return {a.x * k, a.y * k}; }
inline Vec2 operator*(float k, Vec2 a) { return {a.x * k, a.y * k}; }
inline float dot(Vec2 a, Vec2 b) { return a.x * b.x + a.y * b.y; }
inline float cross(Vec2 a, Vec2 b) { return a.x * b.y - a.y * b.x; }
inline float len(Vec2 a) { return std::sqrt(dot(a, a)); }
inline float dist(Vec2 a, Vec2 b) { return len(a - b); }
inline float dist2(Vec2 a, Vec2 b) {
  Vec2 d = a - b;
  return dot(d, d);
}
inline Vec2 dirOf(float heading) { return {std::cos(heading), std::sin(heading)}; }
inline Vec2 rightOf(Vec2 d) { return {d.y, -d.x}; }
inline Vec2 rotate(Vec2 v, float a) {
  float c = std::cos(a), s = std::sin(a);
  return {c * v.x - s * v.y, s * v.x + c * v.y};
}
inline float wrapAngle(float a) {
  a = std::fmod(a + PI_F, 2 * PI_F);
  if (a < 0) a += 2 * PI_F;
  return a - PI_F;
}

// splitmix64: small, fast, and identical on every machine, so a seed is a city.
struct Rng {
  uint64_t s;
  explicit Rng(uint64_t seed = 1) : s(seed * 0x9E3779B97F4A7C15ull + 0x2545F4914F6CDD1Dull) {}
  uint64_t next() {
    uint64_t z = (s += 0x9E3779B97F4A7C15ull);
    z = (z ^ (z >> 30)) * 0xBF58476D1CE4E5B9ull;
    z = (z ^ (z >> 27)) * 0x94D049BB133111EBull;
    return z ^ (z >> 31);
  }
  float uniform() { return float(next() >> 40) * (1.0f / 16777216.0f); }
  float uniform(float a, float b) { return a + (b - a) * uniform(); }
  int below(int n) { return int(next() % uint64_t(n)); }
  float sign() { return uniform() < 0.5f ? -1.f : 1.f; }
};

#pragma once
// Drawing the world with raylib, shared by the viewer and the cameras (guide step 7), so the
// network sees exactly what you see. World frame (x east, y north) maps to raylib (x, height, -y).
#include <cstdint>
#include "world.hpp"
// raylib last: it #defines colour names like RED and GREEN
#include "raylib.h"

namespace cam {
constexpr int W = 64, H = 32;  // each camera's image
constexpr int SS = 4;          // drawn at 256x128, then averaged 4x4: thin lane lines stop flickering
constexpr float HEIGHT = 1.3f;    // windscreen, 1.3 m up
constexpr float FORWARD = 1.9f;   // m ahead of the rear axle
constexpr float WIDE_FOVY = 82;   // about 120 degrees across at 2:1
constexpr float NARROW_FOVY = 18; // about 35 degrees across, for distant lights
}  // namespace cam

constexpr uint32_t SKY = 0x9CC7E8;

Vector3 V3(Vec2 p, float h = 0);
Color hex(uint32_t rgb, unsigned char a = 255);
Color shade(Color c, float k);

// How the weather looks: sky, fog, how much light there is. plain: a clear noon, drawn exactly
// as it was before there was weather (no shader at all).
struct Sight {
  Color sky;
  Vector3 fog;       // colour, 0..1
  float density;     // 1/m: Koschmieder's extinction coefficient, 3.912 / visibility
  float ambient;     // 0..1 of daylight on every surface
  bool headlights;
  bool plain;
};
Sight sightOf(const Weather& w);
// Everything drawn between these is lit and fogged for w's weather, as seen from `eye`.
void beginSight(const World& w, Vector3 eye);
// The same for any scene: headlamps at `lamp` pointing along `dir` (unit), lit after dark if `lamps`.
void beginSight(const Weather& wx, Vector3 eye, Vector3 lamp, Vector3 dir, bool lamps);
// Inside beginSight/endSight: what a mesh drawn with DrawMesh should be shaded with.
Shader sightShader();
// Something that makes its own light (a lamp): full brightness whatever the hour, until glow(false).
void glow(bool lit);
void endSight();
void unloadSight();
// Rain on a camera's image: bright streaks, deterministic in (time, pixel).
void rainOnImage(const World& w, uint8_t* rgb, int width, int height, int salt);
// The same for any scene: rain 0..1 at time t, the step `dt` long.
void rainOnImage(float rain, double t, float dt, uint8_t* rgb, int width, int height, int salt);
// A camera's render target averaged down SS x SS into W x H RGB, top row first.
void readCamera(const RenderTexture2D& rt, uint8_t* out);

// drawEgo false for the cameras: a bonnet filling the bottom third would waste pixels.
void drawWorld(const World& w, bool overlay, bool drawEgo, bool detail = false);
Camera3D windscreenCamera(const Car& c, float fovy);

// Both cameras, rendered off screen. capture() writes the stacked 64x64x3 image the network
// reads: wide camera in rows 0-31, narrow in rows 32-63, top row first, RGB.
// One target per camera: both views are drawn before either is read back, so the GPU draws the
// first while the second is being sent, and the CPU waits for it once a frame, not twice.
struct CameraRig {
  RenderTexture2D rt{}, rt2{};  // wide, narrow
  // For a mode with no window of its own: a hidden one, then load(). False if GL is missing.
  bool open(const char* title);
  void close();  // unload(), and close that window
  void load();
  void unload();
  void capture(const World& w, uint8_t* out);

 private:
  void shoot(const World& w, float fovy, RenderTexture2D& target);
};

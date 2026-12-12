// Drawing the world, and the two cameras of guide step 7.
#include "render.hpp"
#include "street.hpp"
#include <algorithm>
#include <cmath>
#include "raymath.h"
#include "rlgl.h"

namespace {
// A box of length l (along heading), width w and height h, standing at `base` above the ground.
void box(Vec2 c, float yaw, float base, float l, float w, float h, Color col) {
  rlPushMatrix();
  rlTranslatef(c.x, base + h / 2, -c.y);
  rlRotatef(yaw * RAD2DEG, 0, 1, 0);
  DrawCube({0, 0, 0}, l, h, w, col);
  rlPopMatrix();
}

// ---- weather the cameras can see ----------------------------------------------------------
// One shader for everything in the world. rlgl batches vertices already moved into world
// space, so vertexPosition is where the fragment is and the shader can measure from it.
const char* SIGHT_VS = R"(#version 330
in vec3 vertexPosition; in vec2 vertexTexCoord; in vec4 vertexColor;
uniform mat4 mvp;
out vec2 fragTexCoord; out vec4 fragColor; out vec3 fragPos;
void main() {
  fragTexCoord = vertexTexCoord; fragColor = vertexColor; fragPos = vertexPosition;
  gl_Position = mvp * vec4(vertexPosition, 1.0);
})";
const char* SIGHT_FS = R"(#version 330
in vec2 fragTexCoord; in vec4 fragColor; in vec3 fragPos;
uniform sampler2D texture0; uniform vec4 colDiffuse;
uniform vec3 eye; uniform vec3 fogColor; uniform float fogDensity;
uniform float ambient; uniform float emissive;
uniform vec3 lampPos; uniform vec3 lampDir; uniform float lampOn;
out vec4 finalColor;
void main() {
  vec4 base = texture(texture0, fragTexCoord) * colDiffuse * fragColor;
  // Headlights: a cone ahead of the car, half as bright at 30 m, on top of what daylight is left.
  vec3 to = fragPos - lampPos;
  float r = length(to);
  float beam = lampOn * smoothstep(0.78, 0.96, dot(to / max(r, 0.01), lampDir)) / (1.0 + (r / 30.0) * (r / 30.0));
  float light = mix(clamp(ambient + beam, 0.0, 1.0), 1.0, emissive);
  // Fog (Koschmieder): contrast falls as exp(-density x distance). A lamp carries further.
  float clear = exp(-distance(fragPos, eye) * fogDensity * (1.0 - 0.5 * emissive));
  finalColor = vec4(mix(fogColor, base.rgb * light, clear), base.a);
})";

struct SightShader {
  Shader sh{};
  bool loaded = false, on = false;
  int eye = -1, fogColor = -1, fogDensity = -1, ambient = -1, emissive = -1, lampPos = -1, lampDir = -1, lampOn = -1;
} sight;


Color blend(Color a, Color b, float t) {
  return Color{(unsigned char)(a.r + (b.r - a.r) * t), (unsigned char)(a.g + (b.g - a.g) * t),
               (unsigned char)(a.b + (b.b - a.b) * t), a.a};
}

void drawCar(Vec2 c, float yaw, Color body, bool lights) {
  Vec2 f = dirOf(yaw), r = rightOf(f);
  if (lights) {  // after dark: head and tail lamps
    glow(true);
    for (float s : {-0.62f, 0.62f}) {
      box(c + f * (spec::HALF_L - 0.02f) + r * s, yaw, 0.58f, 0.08f, 0.36f, 0.16f, hex(0xFFF6DC));
      box(c - f * (spec::HALF_L - 0.02f) + r * s, yaw, 0.66f, 0.08f, 0.36f, 0.14f, hex(0xE0241C));
    }
    glow(false);
  }
  box(c, yaw, 0.2f, spec::LENGTH, 1.85f, 0.72f, body);
  box(c - f * 0.25f, yaw, 0.92f, 2.5f, 1.6f, 0.55f, shade(body, 0.45f));
  float axles[2] = {-spec::CENTER_OFFSET, spec::L - spec::CENTER_OFFSET};
  for (float a : axles)
    for (float s : {-0.8f, 0.8f}) box(c + f * a + r * s, yaw, 0, 0.66f, 0.26f, 0.66f, hex(0x18191B));
}
}  // namespace

// A lamp, or anything else that makes its own light: drawn at full brightness whatever the hour.
void glow(bool lit) {
  if (!sight.on) return;
  rlDrawRenderBatchActive();
  float v = lit ? 1.f : 0.f;
  SetShaderValue(sight.sh, sight.emissive, &v, SHADER_UNIFORM_FLOAT);
}

Shader sightShader() { return sight.on ? sight.sh : Shader{rlGetShaderIdDefault(), rlGetShaderLocsDefault()}; }

Vector3 V3(Vec2 p, float h) { return {p.x, h, -p.y}; }
Color hex(uint32_t rgb, unsigned char a) {
  return Color{(unsigned char)((rgb >> 16) & 255), (unsigned char)((rgb >> 8) & 255), (unsigned char)(rgb & 255), a};
}
Color shade(Color c, float k) {
  return Color{(unsigned char)(c.r * k), (unsigned char)(c.g * k), (unsigned char)(c.b * k), c.a};
}

Sight sightOf(const Weather& w) {
  Sight s;
  s.plain = w.fog <= 0 && w.daylight >= 1 && w.rain <= 0;
  // Visibility from 4 km on a clear day down to 40 m in the densest fog, on a log scale;
  // Koschmieder: the eye loses an object when contrast is down to 2%, at 3.912 / density.
  float visibility = 4000.f * std::pow(0.01f, std::clamp(w.fog, 0.f, 1.f));
  s.density = w.fog > 0 ? 3.912f / visibility : 0;
  float day = std::clamp(w.daylight, 0.f, 1.f);
  s.ambient = 0.05f + 0.95f * day;
  s.headlights = day < 0.5f;
  Color clear = shade(hex(SKY), 0.06f + 0.94f * day), grey = shade(hex(0xBFC4C9), 0.08f + 0.92f * day);
  float murk = std::clamp(1.6f * w.fog + 0.4f * w.rain, 0.f, 1.f);
  s.sky = blend(clear, grey, murk);
  s.fog = {grey.r / 255.f, grey.g / 255.f, grey.b / 255.f};
  return s;
}

void beginSight(const World& w, Vector3 eye) {
  Vec2 f = dirOf(w.ego.car.yaw), nose = carPos(w.ego.car) + f * spec::FRONT_OFFSET;
  beginSight(w.weather, eye, V3(nose, 0.7f), Vector3Normalize({f.x, -0.06f, -f.y}), w.hasEgo);
}

void beginSight(const Weather& wx, Vector3 eye, Vector3 lamp, Vector3 dir, bool lamps) {
  Sight s = sightOf(wx);
  sight.on = false;
  if (s.plain) return;
  if (!sight.loaded) {
    sight.sh = LoadShaderFromMemory(SIGHT_VS, SIGHT_FS);
    sight.loaded = true;
    sight.eye = GetShaderLocation(sight.sh, "eye"), sight.fogColor = GetShaderLocation(sight.sh, "fogColor");
    sight.fogDensity = GetShaderLocation(sight.sh, "fogDensity"), sight.ambient = GetShaderLocation(sight.sh, "ambient");
    sight.emissive = GetShaderLocation(sight.sh, "emissive"), sight.lampPos = GetShaderLocation(sight.sh, "lampPos");
    sight.lampDir = GetShaderLocation(sight.sh, "lampDir"), sight.lampOn = GetShaderLocation(sight.sh, "lampOn");
  }
  float zero = 0, lampOn = s.headlights && lamps ? 1.f : 0.f;
  BeginShaderMode(sight.sh);
  SetShaderValue(sight.sh, sight.eye, &eye, SHADER_UNIFORM_VEC3);
  SetShaderValue(sight.sh, sight.fogColor, &s.fog, SHADER_UNIFORM_VEC3);
  SetShaderValue(sight.sh, sight.fogDensity, &s.density, SHADER_UNIFORM_FLOAT);
  SetShaderValue(sight.sh, sight.ambient, &s.ambient, SHADER_UNIFORM_FLOAT);
  SetShaderValue(sight.sh, sight.emissive, &zero, SHADER_UNIFORM_FLOAT);
  SetShaderValue(sight.sh, sight.lampPos, &lamp, SHADER_UNIFORM_VEC3);
  SetShaderValue(sight.sh, sight.lampDir, &dir, SHADER_UNIFORM_VEC3);
  SetShaderValue(sight.sh, sight.lampOn, &lampOn, SHADER_UNIFORM_FLOAT);
  sight.on = true;
}

void endSight() {
  if (sight.on) EndShaderMode();
  sight.on = false;
}

void unloadSight() {
  if (sight.loaded) UnloadShader(sight.sh);
  sight.loaded = false;
}

void rainOnImage(const World& w, uint8_t* rgb, int width, int height, int salt) {
  rainOnImage(w.weather.rain, w.t, World::DT, rgb, width, height, salt);
}

void rainOnImage(float rain, double t, float dt, uint8_t* rgb, int width, int height, int salt) {
  if (rain <= 0) return;
  // Each streak is two pixels tall and lives for one frame. About 4% of pixels in a downpour.
  uint32_t frame = (uint32_t)std::lround(t / dt);
  for (int y = 0; y + 1 < height; ++y)
    for (int x = 0; x < width; ++x) {
      uint32_t h = (frame * 2654435761u) ^ (uint32_t(x) * 40503u) ^ (uint32_t(y) * 69069u) ^ (uint32_t(salt) * 362437u);
      h ^= h >> 15, h *= 2246822519u, h ^= h >> 13, h *= 3266489917u, h ^= h >> 16;
      if ((h & 0xFFFF) > rain * 0.04f * 65535) continue;
      for (int k = 0; k < 2; ++k)
        for (int c = 0; c < 3; ++c) {
          uint8_t& p = rgb[((y + k) * width + x) * 3 + c];
          p = uint8_t(p + (200 - p) * 0.45f);
        }
    }
}

void drawWorld(const World& w, bool overlay, bool drawEgo, bool detail) {
  const City& city = w.city;
  const float E = city.extent(), my = 0.035f;
  // A wet road is darker; ice glazes it; snow covers it and most of the paint.
  const Weather& wx = w.weather;
  const Color snow = hex(0xDDE1E5);
  const bool icy = wx.tempC <= 0 && wx.wetness > 0 && wx.white <= 0;
  Color asphalt = shade(hex(0x3A3C40), 1 - 0.3f * std::clamp(wx.wetness, 0.f, 1.f) * (icy ? 0 : 1));
  if (icy) asphalt = blend(asphalt, hex(0x7C8A96), 0.35f);
  asphalt = blend(asphalt, snow, 0.9f * wx.white);
  const Color yellow = blend(hex(0xF2C230), snow, 0.85f * wx.white), white = blend(hex(0xF2F2EE), snow, 0.85f * wx.white);
  const bool dark = sightOf(wx).headlights;
  DrawPlane({E / 2, 0, -E / 2}, {E + 500, E + 500}, blend(hex(0x8F9A78), snow, wx.white));
  DrawCube({E / 2, 0.005f, -E / 2}, E + 53, 0.01f, E + 53, blend(hex(0xC9C5BC), snow, wx.white));

  for (auto& n : city.nodes) {
    DrawCube(V3(n.p, 0.02f), 7, 0.02f, 7, asphalt);
    if (n.arm[0]) {
      Vec2 m = n.p + Vec2{City::BLOCK / 2, 0};
      DrawCube(V3(m, 0.02f), City::BLOCK, 0.02f, 7, asphalt);
      for (float o : {-0.15f, 0.15f}) DrawCube(V3(m + Vec2{0, o}, my), 68, 0.01f, 0.12f, yellow);
      for (float o : {-3.3f, 3.3f}) DrawCube(V3(m + Vec2{0, o}, my), 73, 0.01f, 0.12f, white);
    }
    if (n.arm[1]) {
      Vec2 m = n.p + Vec2{0, City::BLOCK / 2};
      DrawCube(V3(m, 0.02f), 7, 0.02f, City::BLOCK, asphalt);
      for (float o : {-0.15f, 0.15f}) DrawCube(V3(m + Vec2{o, 0}, my), 0.12f, 0.01f, 68, yellow);
      for (float o : {-3.3f, 3.3f}) DrawCube(V3(m + Vec2{o, 0}, my), 0.12f, 0.01f, 73, white);
    }
    if (n.signal < 0) continue;
    for (int d = 0; d < 4; ++d) {  // zebra crossings on every arm of a signalised junction
      if (!n.arm[d]) continue;
      Vec2 D = dirVec(d), R = rightOf(D);
      bool ew = d % 2 == 0;
      for (int k = -3; k <= 3; ++k)
        DrawCube(V3(n.p + D * 4.7f + R * (k * 0.95f), my), ew ? 2.2f : 0.5f, 0.01f, ew ? 0.5f : 2.2f, white);
    }
  }

  for (int id : city.streetLanes) {  // stop lines and signal heads (far side, right)
    const Lane& L = city.lanes[id];
    if (L.signal < 0) continue;
    Vec2 D = dirVec(L.dir), R = rightOf(D);
    bool ew = L.dir % 2 == 0;
    DrawCube(V3(L.pts.back().p - D * 0.3f, my), ew ? 0.45f : 3.3f, 0.01f, ew ? 3.3f : 0.45f, white);
    // On the far arm's kerb; at a T-junction with no far arm, on the far sidewalk (6.9 m
    // would put it inside the building line at 6.5 m).
    float across = city.nodes[L.node].arm[L.dir] ? 6.9f : 5.6f;
    Vec2 pole = city.nodes[L.node].p + D * across + R * 4.6f;
    // Post-mounted at the lowest height the US rules allow (housing bottom 8 ft, 2.44 m).
    // Stopped at the line the cameras are ~16 m back and level, and the narrow one sees
    // 9 degrees up: this keeps all three lamps in it. At 4.3-5.2 m (step 10 found) the head
    // left the narrow camera ~10 m before the line and a stopped car couldn't tell red
    // from green.
    constexpr float BASE = 2.45f, TALL = 1.3f;
    DrawCylinder(V3(pole), 0.09f, 0.09f, BASE + TALL, 6, hex(0x2E3033));
    box(pole, L.pts.back().heading, BASE, 0.5f, 0.6f, TALL, hex(0x1B1C1E));
    Light li = city.lightAt(id, w.t);
    // Flat, hooded lenses on the front face: a camera sees its own light, not the side of
    // the cross street's (the network in steps 7-11 has to learn which light is its own).
    const float lampY[3] = {BASE + 1.08f, BASE + 0.65f, BASE + 0.22f};
    const Color lit[3] = {hex(0xFF3B30), hex(0xFFC21A), hex(0x2EE86B)};
    const Color off[3] = {hex(0x4A1512), hex(0x4A3A10), hex(0x0F3A1D)};
    const Light which[3] = {Light::Red, Light::Yellow, Light::Green};
    for (int k = 0; k < 3; ++k) {
      if (li == which[k]) glow(true);
      DrawCylinderEx(V3(pole - D * 0.25f, lampY[k]), V3(pole - D * 0.28f, lampY[k]), 0.18f, 0.18f, 16,
                     li == which[k] ? lit[k] : off[k]);
      if (li == which[k]) glow(false);
      box(pole - D * 0.38f, L.pts.back().heading, lampY[k] + 0.19f, 0.26f, 0.44f, 0.04f, hex(0x1B1C1E));
    }
  }

  if (detail) studio::street(w);
  else for (auto& b : city.buildings) {
    Color c = hex(b.color);
    DrawCube(V3(b.c, b.h / 2), 2 * b.half.x, b.h, 2 * b.half.y, c);
    for (float y = 3; y < b.h - 1.5f; y += 3.2f)  // window bands
      DrawCube(V3(b.c, y), 2 * b.half.x + 0.04f, 0.9f, 2 * b.half.y + 0.04f, shade(c, 0.7f));
    DrawCubeWires(V3(b.c, b.h / 2), 2 * b.half.x, b.h, 2 * b.half.y, shade(c, 0.55f));
  }

  for (int i = 0; i < (int)w.npcs.size(); ++i)
    if (w.npcs[i].live) {
      Sample q = w.npcPose(i);
      drawCar(q.p, q.heading, hex(w.npcs[i].color), dark);
    }
  if (w.hasEgo && drawEgo) drawCar(carCentre(w.ego.car), w.ego.car.yaw, hex(0xF7F7F5), dark);
  if (!detail) for (auto& p : w.peds) {
    DrawCylinder(V3(p.pos), 0.22f, 0.2f, 1.25f, 8, hex(p.color));
    DrawSphere(V3(p.pos, 1.47f), 0.19f, hex(0xC99A74));
  }

  if (overlay) {
    for (int id = 0; id < (int)city.lanes.size(); ++id) {
      const Lane& L = city.lanes[id];
      Color col = !L.connector ? Fade(WHITE, 0.6f) : w.reservation[id] >= 0 ? hex(0xFF3B30) : Fade(SKYBLUE, 0.7f);
      for (size_t i = 0; i + 2 < L.pts.size(); i += 2) DrawLine3D(V3(L.pts[i].p, 0.1f), V3(L.pts[i + 2].p, 0.1f), col);
    }
    if (w.hasEgo)
      for (double s = w.ego.s; s < w.ego.s + 80; s += 1)
        DrawLine3D(V3(w.ego.route.at(s).p, 0.15f), V3(w.ego.route.at(s + 1).p, 0.15f), MAGENTA);
  }
}

Camera3D windscreenCamera(const Car& c, float fovy) {
  Vec2 f = dirOf(c.yaw), p = carPos(c) + f * cam::FORWARD;
  Camera3D k{};
  k.position = V3(p, cam::HEIGHT);
  k.target = V3(p + f * 10.f, cam::HEIGHT);  // level: the horizon sits mid-frame
  k.up = {0, 1, 0};
  k.fovy = fovy;
  k.projection = CAMERA_PERSPECTIVE;
  return k;
}

namespace {
rlRenderBatch ring;
bool ringLoaded = false;
}  // namespace

bool CameraRig::open(const char* title) {
  SetTraceLogLevel(LOG_WARNING);
  SetConfigFlags(FLAG_WINDOW_HIDDEN);  // the cameras render off screen; no window needed
  InitWindow(320, 200, title);
  if (!IsWindowReady()) return false;
  // raylib's batch (cars, signs, lamps) rewrites one vertex buffer at every flush, and macOS's
  // GL submits all the work queued so far whenever that buffer is still in use. A ring of eight
  // lets each flush fill a buffer the GPU is done with; what is drawn is the same.
  ring = rlLoadRenderBatch(8, 8192), ringLoaded = true;
  rlSetRenderBatchActive(&ring);
  load();
  return true;
}

void CameraRig::close() {
  unload();
  if (ringLoaded) rlSetRenderBatchActive(nullptr), rlUnloadRenderBatch(ring), ringLoaded = false;
  CloseWindow();
}

void CameraRig::load() {
  rt = LoadRenderTexture(cam::W * cam::SS, cam::H * cam::SS);
  rt2 = LoadRenderTexture(cam::W * cam::SS, cam::H * cam::SS);
}
void CameraRig::unload() { UnloadRenderTexture(rt), UnloadRenderTexture(rt2); }

void CameraRig::capture(const World& w, uint8_t* out) {
  shoot(w, cam::WIDE_FOVY, rt);
  shoot(w, cam::NARROW_FOVY, rt2);
  readCamera(rt, out);
  readCamera(rt2, out + cam::W * cam::H * 3);
  rainOnImage(w, out, cam::W, cam::H, 1);
  rainOnImage(w, out + cam::W * cam::H * 3, cam::W, cam::H, 2);
}

void CameraRig::shoot(const World& w, float fovy, RenderTexture2D& target) {
  Camera3D k = windscreenCamera(w.ego.car, fovy);
  BeginTextureMode(target);
  ClearBackground(sightOf(w.weather).sky);
  BeginMode3D(k);
  beginSight(w, k.position);
  drawWorld(w, false, false);
  endSight();
  EndMode3D();
  EndTextureMode();
}

// glReadPixels on the target's framebuffer (macOS's GL copies a whole texture back for
// glGetTexImage, which LoadImageFromTexture uses), then SS x SS pixels averaged to one.
void readCamera(const RenderTexture2D& rt, uint8_t* out) {
  const int RW = cam::W * cam::SS, RH = cam::H * cam::SS, N = cam::SS * cam::SS;
  rlEnableFramebuffer(rt.id);
  uint8_t* px = rlReadScreenPixels(RW, RH);  // RGBA, top row first
  rlDisableFramebuffer();
  for (int y = 0; y < cam::H; ++y)
    for (int x = 0; x < cam::W; ++x) {
      int acc[3] = {0, 0, 0};
      for (int sy = 0; sy < cam::SS; ++sy) {
        const uint8_t* row = px + size_t(y * cam::SS + sy) * RW * 4;
        for (int sx = 0; sx < cam::SS; ++sx)
          for (int c = 0; c < 3; ++c) acc[c] += row[(x * cam::SS + sx) * 4 + c];
      }
      for (int c = 0; c < 3; ++c) out[(y * cam::W + x) * 3 + c] = uint8_t((acc[c] + N / 2) / N);
    }
  MemFree(px);
}

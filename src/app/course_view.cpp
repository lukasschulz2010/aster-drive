// The course viewer: a generated road or trail in 3D with the dynamic car on it, driven by
// the course driver (or by you), in any weather, with the telemetry panel and engine sound.
// `fsdsim course-drive --kind mountain --seed 3 --car offroader --weather snow`.
//
// What is drawn comes from the course itself: the ground mesh from Course::height (the
// natural ground, with the road's cuttings and embankments), the road from its cross-sections
// (grade, bank, widths, surfaces, lane lines), bridges and tunnels from its zones. The car is
// drawn where the physics has it, pitched and rolled.
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <string>
#include "course_drive.hpp"
#include "dash.hpp"
#include "engine_sound.hpp"
#include "course_render.hpp"
#include "display.hpp"
#include "netdrive.hpp"
#include "render.hpp"

namespace {
EngineSound engineSound;
void engineAudio(void* buffer, unsigned int frames) { engineSound.render((float*)buffer, (int)frames, 44100); }

const char* zoneText(uint8_t z) {
  static std::string s;
  s.clear();
  const char* names[] = {"BRIDGE", "TUNNEL", "ROADWORKS", "DAMAGED", "UNMARKED", "UNPAVED", "ON-RAMP"};
  for (int k = 0; k < 7; ++k)
    if (z & (1 << k)) s += std::string(s.empty() ? "" : "  ") + names[k];
  return s.c_str();
}
}  // namespace

int runCourseView(const std::string& kindName, int seed, float km, const std::string& carName0, const Weather& wx0, const char* shot,
                  float shotAt, bool mute, const char* netPath, bool mix) {
  CourseKind kind;
  if (!courseKindByName(kindName, kind)) return std::printf("no course kind '%s'\n", kindName.c_str()), 1;
  if (mix && seed >= 2000) return std::puts("Seeds 2000+ are the final race."), 1;
  std::string carName = carName0;
  SetConfigFlags(FLAG_MSAA_4X_HINT | FLAG_WINDOW_RESIZABLE);
  InitWindow(1280, 720, "fsdsim course");
  SetTargetFPS(60);
  CourseWorld w;
  CourseScene scene;
  studio::Display display;
  studio::Wheels wheels;
  bool enhanced = !shot && studio::requested(), detail = false, clean = false;
  const char* weathers[] = {"dry", "rain", "storm", "snow", "ice", "fog", "night", "rain+night"};
  int weatherIdx = 0;
  Weather wx = wx0;
  for (int k = 0; k < 8; ++k)
    if (wx0.name == weathers[k]) weatherIdx = k;
  // --net: the network drives (D hands the wheel to the course driver and back); after each
  // of its events the course driver takes over for 15 s, as when judging.
  CameraRig rig;
  NetDriver drv;
  bool haveNet = false, netWheel = true;
  if (netPath) {
    rig.load();
    if (!(haveNet = drv.load(netPath))) std::printf("can't load %s; the course driver drives\n", netPath);
  }
  Image inset = GenImageColor(64, 64, BLACK);
  Texture2D insetTex = LoadTextureFromImage(inset);
  auto load = [&] {
    if (mix) {  // the seed's own course, car and weather, as recorded and judged
      CourseConditions cc = conditionsOf(seed);
      kind = cc.kind, carName = cc.car, wx = cc.weather;
    }
    w.init({kind, (uint64_t)seed, km * 1000}, carName, wx);
    wheels = {};
    display.last = -1;
    w.external = haveNet && netWheel;
    scene.build(*w.course, wx);
  };
  load();
  auto advance = [&] {
    if (haveNet && w.netDriving()) w.externalCmd = drv.decide(w, rig, scene);
    else if (haveNet && w.external) drv.watch(w, rig, scene);
    w.step();
    wheels.advance(CourseWorld::DT, &w.dyn.telemetry(), w.car.v);
  };
  std::printf("%s %d: %.1f km, %zu ground meshes, %zu road meshes, %zu trees, %zu cones\n", courseKindName(kind), seed,
              w.course->length() / 1000, scene.ground.size(), scene.road.size(), w.course->trees.size(), w.course->cones.size());

  AudioStream voice{};
  bool sound = false;
  if (!shot && !mute) {
    InitAudioDevice();
    if (IsAudioDeviceReady()) {
      voice = LoadAudioStream(44100, 32, 1);
      SetAudioStreamCallback(voice, engineAudio);
      PlayAudioStream(voice);
      sound = true;
    }
  }
  if (shot)
    while (w.t < shotAt && !w.finished) advance();

  const int speeds[] = {1, 2, 4, 8, 16};
  int speedIdx = 0, camMode = 0, shotFrame = 0;
  bool paused = false, showDash = !enhanced;
  double acc = 0;
  float camYaw = w.car.yaw;
  Camera3D cam{};
  cam.projection = CAMERA_PERSPECTIVE;
  while (!WindowShouldClose()) {
    if (IsKeyPressed(KEY_M)) w.manual = !w.manual;
    if (IsKeyPressed(KEY_D) && haveNet) netWheel = !netWheel, w.external = netWheel;
    if (!shot && IsKeyPressed(KEY_G)) {
      enhanced = !enhanced;
      camMode = 0;
      showDash = !enhanced;
      display.last = -1;
    }
    if (IsKeyPressed(KEY_F1)) detail = !detail;
    if (IsKeyPressed(KEY_I)) clean = !clean;
    if (IsKeyPressed(KEY_C)) {
      camMode = (camMode + 1) % (enhanced ? 5 : 3);
      display.last = -1;
    }
    if (enhanced && camMode == 0) display.input();
    if (IsKeyPressed(KEY_T)) showDash = !showDash;
    if (IsKeyPressed(KEY_S)) engineSound.on = !engineSound.on;
    if (IsKeyPressed(KEY_SPACE)) paused = !paused;
    if (IsKeyPressed(KEY_EQUAL)) speedIdx = std::min(speedIdx + 1, 4);
    if (IsKeyPressed(KEY_MINUS)) speedIdx = std::max(speedIdx - 1, 0);
    bool reload = false;
    if (IsKeyPressed(KEY_W)) weatherIdx = (weatherIdx + 1) % 8, weatherByName(weathers[weatherIdx], wx), w.setWeather(wx), reload = true;
    if (IsKeyPressed(KEY_R)) reload = true;
    if (IsKeyPressed(KEY_N) && seed < 1999) ++seed, reload = true;
    if (IsKeyPressed(KEY_K)) kind = CourseKind((int(kind) + 1) % COURSE_KINDS), reload = true;
    if (reload) {
      display.last = -1;
      if (IsKeyPressed(KEY_W)) {  // new weather: same course, same place; only the colours change
        scene.build(*w.course, wx);
      } else {
        load(), camYaw = w.car.yaw;
      }
    }
    w.manualCmd.accel = IsKeyDown(KEY_UP) ? 2.5f : IsKeyDown(KEY_DOWN) ? -6.f : -0.3f;
    w.manualCmd.steer = IsKeyDown(KEY_LEFT) ? 0.45f : IsKeyDown(KEY_RIGHT) ? -0.45f : 0.f;
    if (!paused && !shot && !w.finished) {
      acc += std::min(GetFrameTime(), 0.1f) * speeds[speedIdx];
      for (int n = 0; acc >= CourseWorld::DT && n < 60; ++n) advance(), acc -= CourseWorld::DT;
    }
    const Telemetry& t = w.dyn.telemetry();
    engineSound.rpm = t.rpm, engineSound.speed = t.speed, engineSound.electric = t.electric;
    engineSound.load = t.electric ? t.engineTorque / 340.f : t.throttle;
    engineSound.cylinders = t.cylinders;
    if (paused || w.finished) engineSound.load = 0, engineSound.speed = 0;
    if (shot) camMode = shotFrame / 3;

    // ---- cameras: chase, windscreen, high above
    float centre[3], yaw, pitch, roll;
    w.dyn.pose(centre, yaw, pitch, roll);
    camYaw += wrapAngle(yaw - camYaw) * (shot ? 1.f : 0.08f);
    Vec2 f = dirOf(camYaw), cc{centre[0], centre[1]};
    const Course& c = *w.course;
    cam.up = {0, 1, 0};
    cam.fovy = 60;
    if (camMode == 0) {
      Vec2 back = cc - f * 10.f;
      float z = std::max<float>(centre[2] + 3.6f, (float)c.height(back.x, back.y) + 1.5f);
      if (c.at(w.s).zone & Z_TUNNEL) z = std::min(z, (float)c.at(w.s).z + 4.8f);  // under the ceiling
      cam.position = at3(back.x, back.y, z);
      cam.target = at3(cc.x + f.x * 8, cc.y + f.y * 8, centre[2] + 0.8f);
    } else if (camMode == 1) {
      Vec2 fy = dirOf(yaw), eye = cc + fy * 0.3f;
      cam.position = at3(eye.x, eye.y, centre[2] + 0.75f);
      cam.target = at3(eye.x + fy.x * 20 * std::cos(pitch), eye.y + fy.y * 20 * std::cos(pitch), centre[2] + 0.75f + 20 * std::sin(pitch) - 0.6f);
      cam.fovy = 55;
    } else {
      cam.position = at3(cc.x - f.x * 60, cc.y - f.y * 60, centre[2] + 140);
      cam.target = at3(cc.x + f.x * 40, cc.y + f.y * 40, centre[2]);
    }

    const Weather here = w.weatherHere();
    const Sight sight = sightOf(wx);
    BeginDrawing();
    ClearBackground(sight.sky);
    const bool film = enhanced && camMode != 2;
    if (film) display.draw(w, scene, cam, wheels, camMode);
    else {
      BeginMode3D(cam);
      scene.draw(w, cam.position, camMode != 1);
      EndMode3D();
    }
    if (!film && wx.rain > 0 && !(c.at(w.s).zone & Z_TUNNEL)) {
      int n = int(wx.rain * 500), frame = int(w.t / CourseWorld::DT);
      for (int i = 0; i < n; ++i) {
        unsigned h = unsigned(i) * 2654435761u ^ unsigned(frame) * 40503u;
        h ^= h >> 15, h *= 2246822519u, h ^= h >> 13;
        int x = int(h % unsigned(GetScreenWidth())), y = int((h >> 12) % unsigned(GetScreenHeight()));
        DrawLine(x, y, x - 3, y + 18, Fade(hex(0xDDE6EE), 0.35f));
      }
    }

    // ---- what the driver knows: where it is, what limits it, what has gone wrong
    const CoursePoint p = c.at(w.s);
    static const char* cams[] = {"chase", "windscreen", "above", "front", "crane"};
    if (!clean && enhanced && !detail) {
      const char* driver = w.manual ? "Manual" : w.netDriving() ? "Network" : w.external ? "Takeover" : "Rules";
      studio::compact(driver, cams[camMode], wx.name.c_str(), t.speed, w.s/c.length(), w.total(),
                      speeds[speedIdx], paused, &t, camMode == 1);
    }
    if (!clean && (!enhanced || detail)) {
      DrawRectangle(12, 12, 600, 178, Fade(BLACK, 0.6f));
      int y = 22;
      DrawText(TextFormat("%s %d  |  %s  |  %s", courseKindName(kind), seed, t.car, wx.name.c_str()), 24, y, 22, WHITE);
      y += 30;
      const char* who = w.manual ? "manual (arrow keys)"
                        : w.netDriving() ? TextFormat("network (%d takeovers)", w.takeovers)
                        : w.external ? TextFormat("course driver, takeover %.0f s", w.expertUntil - w.t)
                                     : "course driver";
      DrawText(TextFormat("%s   %5.2f of %.2f km   %02d:%02d   limit %.0f km/h", who, w.s / 1000,
                          c.length() / 1000, int(w.t / 60), int(w.t) % 60, p.limit * 3.6f), 24, y, 18, WHITE);
      y += 24;
      DrawText(TextFormat("%s   grade %+.1f%%   bank %+.1f%%   grip %.2f", surfaceName(p.surface), p.grade * 100, p.cross * 100, w.plan.mu), 24, y, 18,
               WHITE);
      y += 24;
      DrawText(TextFormat("plan %.0f km/h (%s, %.0f m ahead)%s", w.plan.vAllow * 3.6f, w.plan.why, w.plan.lookS, w.plan.leader ? "  following" : ""), 24, y,
               18, hex(0xBBD7FF));
      y += 24;
      const int* k = w.counts;
      DrawText(TextFormat("events %d   collision %d  lane %d  off road %d  rollover %d  stuck %d", w.total(), k[CE_COLLISION], k[CE_LANE],
                          k[CE_OFF_ROAD], k[CE_ROLLOVER], k[CE_STUCK]), 24, y, 18, hex(0xFFC72C));
      y += 24;
      DrawText(TextFormat("camera %s   x%d%s   %s", cams[camMode], speeds[speedIdx], paused ? "  PAUSED" : "", zoneText(p.zone)), 24, y, 18,
               hex(0xBBBBBB));
    }
    if (w.finished) {
      const char* why = w.abandoned ? "Could not get through: three events within 40 m"
                        : !w.refused.empty() ? TextFormat("Stopped: %s", w.refused.c_str())
                                             : "Finished";
      int tw = MeasureText(why, 24);
      DrawRectangle(GetScreenWidth() / 2 - tw / 2 - 16, 70, tw + 32, 44, Fade(BLACK, 0.7f));
      DrawText(why, GetScreenWidth() / 2 - tw / 2, 80, 24, w.abandoned ? hex(0xFF6A5F) : hex(0xFFC72C));
    }
    if (!clean && (!enhanced || detail)) {
      int H = GetScreenHeight();
      DrawRectangle(0, H - 34, GetScreenWidth(), 34, Fade(BLACK, 0.6f));
      DrawText(haveNet ? "D network/course driver  M manual  C camera  W weather  T telemetry  S sound  Space pause  -/= speed  R restart  N next seed  K next kind"
                       : "M manual  C camera  W weather  T telemetry  S sound  Space pause  -/= speed  R restart  N next seed  K next kind",
               16, H - 26, 16, WHITE);
    }
    if (!clean && haveNet && (!enhanced || detail)) {  // what the network saw last: wide over narrow, 3x
      Color* px = (Color*)inset.data;
      for (int i = 0; i < 64 * 64; ++i) px[i] = Color{drv.rec.img[i * 3], drv.rec.img[i * 3 + 1], drv.rec.img[i * 3 + 2], 255};
      UpdateTexture(insetTex, inset.data);
      const int X = GetScreenWidth() - 64 * 3 - 16, Y = 16;
      DrawTextureEx(insetTex, {(float)X, (float)Y}, 0, 3, WHITE);
      DrawRectangleLines(X - 1, Y - 1, 64 * 3 + 2, 64 * 3 + 2, Fade(WHITE, 0.5f));
      const Cmd& c = w.netDriving() ? w.externalCmd : w.expert;
      DrawText(TextFormat("%s: steer %+.1f deg, %+.1f m/s2", w.netDriving() ? "network" : "course driver", c.steer * 57.3f, c.accel), X - 40,
               Y + 64 * 3 + 6, 16, WHITE);
    }
    if (!clean && showDash) dash(t, here);
    EndDrawing();

    if (shot && ++shotFrame % 3 == 0) {
      Image img = LoadImageFromScreen();
      std::string path = std::string(shot) + "-" + std::to_string(shotFrame / 3 - 1) + ".png";
      ExportImage(img, path.c_str());
      UnloadImage(img);
      if (shotFrame / 3 == 3) break;
    }
  }
  display.unload();
  UnloadTexture(insetTex);
  UnloadImage(inset);
  if (haveNet) rig.unload();
  if (sound) {
    StopAudioStream(voice);
    UnloadAudioStream(voice);
    CloseAudioDevice();
  }
  scene.unload();
  unloadSight();
  CloseWindow();
  return 0;
}

// The 3D viewer (raylib). World frame (x east, y north) maps to raylib (x, height, -y).
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <string>
#include "dash.hpp"
#include "engine_sound.hpp"
#include "heat.hpp"
#include "netdrive.hpp"
#include "render.hpp"
#include "display.hpp"
#include "replay.hpp"
#include "viewopts.hpp"

namespace {
void hud(const World& w, int speed, bool paused, int camMode) {
  static const char* cams[] = {"chase", "windscreen", "top-down", "whole city"};
  static const char* turns[] = {"left", "straight", "right"};
  const Ego& e = w.ego;
  char who[64];
  if (e.manual)
    std::snprintf(who, sizeof who, "manual (arrow keys)");
  else if (e.humanDriving)
    std::snprintf(who, sizeof who, "takeover: rules v6 drive for 15 s");
  else if (e.external)
    std::snprintf(who, sizeof who, "network driving");
  else
    std::snprintf(who, sizeof who, "rules v%d driving", e.rules);
  DrawRectangle(12, 12, 560, 156, Fade(BLACK, 0.6f));
  int y = 22;
  DrawText(who, 24, y, 22, e.humanDriving ? hex(0xFF6A5F) : WHITE);
  y += 30;
  DrawText(TextFormat("%4.1f mph   steer %+.3f rad   pedal %+.2f m/s2", e.car.v * 2.23694f, e.cmd.steer,
                      e.cmd.accel), 24, y, 18, WHITE);
  y += 24;
  DrawText(TextFormat("%02d:%02d   %.2f km   next turn %s   %s x%d", int(w.t / 60), int(w.t) % 60, e.odo / 1000,
                      turns[w.nextTurn()], paused ? "PAUSED" : "speed", speed), 24, y, 18, WHITE);
  y += 24;
  const int* c = w.tracker.counts;
  DrawText(TextFormat("interventions %d   collision %d  lane %d  red %d  hesitated %d  stuck %d", w.tracker.total(),
                      c[0], c[1], c[2], c[HESITATED], c[3]), 24, y, 18, hex(0xFFC72C));
  y += 24;
  DrawText(TextFormat("camera: %s", cams[camMode]), 24, y, 18, hex(0xBBBBBB));
  int H = GetScreenHeight();
  DrawRectangle(0, H - 34, GetScreenWidth(), 34, Fade(BLACK, 0.6f));
  DrawText("M manual  1-6 rules  N network  C camera  V network view  H where it looks  L lanes  W weather  T telemetry  S sound  Space pause  -/= speed  R new city",
           16, H - 26, 16, WHITE);
}

// Where the car goes if the wheels stay as they are for 2.5 s: the arc of radius wheelbase / tan(steer).
void drawPath(const Car& c) {
  float k = std::tan(c.steer) / spec::L, yaw = c.yaw, ds = std::max(0.3f, c.v * 2.5f / 24);
  Vec2 p = carPos(c);
  for (int i = 0; i < 24; ++i) {
    Vec2 q = p + dirOf(yaw + k * ds / 2) * ds;
    DrawLine3D(V3(p, 0.12f), V3(q, 0.12f), hex(0x39D0FF));
    p = q, yaw += k * ds;
  }
}

EngineSound engineSound;
void engineAudio(void* buffer, unsigned int frames) { engineSound.render((float*)buffer, (int)frames, 44100); }

// What the network will see (guide step 7): the stacked 64x64 image, drawn 4x with hard pixels.
void netInset(const Texture2D& tex, const char* caption) {
  const int S = 4, X = GetScreenWidth() - 64 * S - 16, Y = 16;
  DrawRectangle(X - 6, Y - 6, 64 * S + 12, 64 * S + 34, Fade(BLACK, 0.6f));
  DrawTexturePro(tex, {0, 0, 64, 64}, {(float)X, (float)Y, 64.f * S, 64.f * S}, {0, 0}, 0, WHITE);
  DrawLine(X, Y + 32 * S, X + 64 * S, Y + 32 * S, Fade(WHITE, 0.5f));
  DrawText(caption, X, Y + 64 * S + 6, 16, WHITE);
}

// Step 10 over the windscreen view, which is the wide camera at full resolution. The wide
// half of the heat is stretched to the screen: same vertical field of view, so rows line up,
// and the screen shows the middle A/2 of the camera's 2:1 width (all of it, letterboxed, on a
// window wider than 2:1). The narrow camera looks down the middle of the same view, so its
// half goes in the small box it covers there, outlined.
void heatOverWindscreen(const Texture2D& heat) {
  float W = GetScreenWidth(), H = GetScreenHeight(), A = W / H;
  if (A <= 2) {
    float f = A / 2;
    DrawTexturePro(heat, {32.f * (1 - f), 0, 64.f * f, 32}, {0, 0, W, H}, {0, 0}, 0, WHITE);
  } else {
    DrawTexturePro(heat, {0, 0, 64, 32}, {(W - 2 * H) / 2, 0, 2 * H, H}, {0, 0}, 0, WHITE);
  }
  float h = H * std::tan(cam::NARROW_FOVY * DEG2RAD / 2) / std::tan(cam::WIDE_FOVY * DEG2RAD / 2);
  Rectangle box{W / 2 - h, H / 2 - h / 2, 2 * h, h};
  DrawRectangleRec(box, Fade(BLACK, 0.25f));
  DrawTexturePro(heat, {0, 32, 64, 32}, box, {0, 0}, 0, WHITE);
  DrawRectangleLinesEx(box, 1, Fade(WHITE, 0.6f));
}
}  // namespace

int runViewer(unsigned long long seed, int rules, int nNpc, int nPed, const char* shot, float shotAt, const char* net,
              int look, const ViewOptions& opts) {
  RunPlayer player;
  if (opts.replay && !player.run.load(opts.replay)) {
    std::printf("can't read %s\n", opts.replay);
    return 1;
  }
  SetConfigFlags(FLAG_MSAA_4X_HINT | FLAG_WINDOW_RESIZABLE);
  InitWindow(1280, 720, opts.replay ? "fsdsim replay" : "fsdsim");
  SetTargetFPS(60);
  World w;
  if (opts.replay) {
    player.start(w);
    nNpc = player.run.nNpc, nPed = player.run.nPed, net = nullptr;
    std::printf("replaying %.0f s: seed %llu, %s, %s\n", player.run.seconds(), (unsigned long long)player.run.seed,
                player.run.car.empty() ? "kinematic car" : player.run.car.c_str(), w.weather.name.c_str());
  } else {
    w.init(seed, nNpc, nPed, true, rules);
  }
  RunRecorder recorder;
  bool saving = opts.save && !opts.replay, replayOver = false;
  if (saving) recorder.begin(w, nNpc, nPed);
  FILE* csv = opts.telemetry ? std::fopen(opts.telemetry, "w") : nullptr;
  if (csv) std::fprintf(csv, "%s\n", telemetryCsvHeader());
  // Engine sound, made from rpm and load (engine_sound.hpp). Not while taking screenshots.
  AudioStream voice{};
  bool sound = false;
  if (w.ego.dyn && !shot && !opts.mute) {
    InitAudioDevice();
    if (IsAudioDeviceReady()) {
      voice = LoadAudioStream(44100, 32, 1);
      SetAudioStreamCallback(voice, engineAudio);
      PlayAudioStream(voice);
      sound = true;
    }
  }
  const char* weathers[] = {"dry", "rain", "storm", "snow", "ice", "fog", "night", "rain+night"};
  int weatherIdx = 0;
  bool showDash = (bool)w.ego.dyn;
  CameraRig rig;
  rig.load();
  NetDriver drv;  // step 9: with --net, the network drives (N switches to the rules and back)
  bool haveNet = net && drv.load(net);
  if (net && !haveNet) std::printf("can't load %s; the rules will drive\n", net);
  w.ego.external = haveNet;
  studio::Batch body;
  studio::Wheels wheels;
  bool enhanced = !shot && studio::requested(), detailHud = false;
  if (enhanced) showDash = false;
  auto step = [&] {
    if (opts.replay) {
      if (!player.feed(w)) {
        replayOver = true;
        return;
      }
    } else if (w.ego.external && !w.tracker.expertDriving(w.t)) {
      w.ego.externalCmd = drv.decide(w, rig);
    } else if (w.ego.external) {
      drv.watch(w, rig);
    }
    if (saving) recorder.step(w);
    w.step();
    wheels.advance(World::DT, w.ego.dyn ? &w.ego.dyn.telemetry() : nullptr, w.ego.car.v);
    if (csv && w.ego.dyn) {
      char row[1024];
      telemetryCsvRow(w.ego.dyn.telemetry(), row, sizeof row);
      std::fprintf(csv, "%s\n", row);
    }
  };
  if (shot)
    for (int i = 0; i < int(shotAt / World::DT); ++i) step();

  const int speeds[] = {1, 2, 4, 8, 16};
  int speedIdx = 0, camMode = 0, shotFrame = 0;
  bool paused = false, overlay = false, netView = shot != nullptr;
  Image blank = GenImageColor(64, 64, BLACK);
  Texture2D netTex = LoadTextureFromImage(blank);  // RGBA8
  SetTextureFilter(netTex, TEXTURE_FILTER_POINT);
  Texture2D heatTex = LoadTextureFromImage(blank);  // step 10: heat as colour + alpha, smooth
  SetTextureFilter(heatTex, TEXTURE_FILTER_BILINEAR);
  UnloadImage(blank);
  uint8_t rgb[64 * 64 * 3], rgba[64 * 64 * 4], heatRGBA[64 * 64 * 4];
  float heat[64 * 64];
  int lookMode = haveNet ? look : 0;  // 0 off, 1 steering, 2 pedal
  if (look && !haveNet) std::puts("--look needs --net");
  double acc = 0;
  float camYaw = w.ego.car.yaw;
  Camera3D cam{};
  cam.projection = CAMERA_PERSPECTIVE;

  while (!WindowShouldClose()) {
    if (!opts.replay) {  // a replay's driver is on the tape
      if (IsKeyPressed(KEY_M)) w.ego.manual = !w.ego.manual;
      for (int k = 1; k <= 6; ++k)
        if (IsKeyPressed(KEY_ZERO + k)) w.ego.rules = k, w.ego.external = false;
      if (IsKeyPressed(KEY_N) && haveNet) w.ego.external = !w.ego.external;
      if (IsKeyPressed(KEY_W)) {  // the kinematic car only sees it; the dynamic car feels it too
        Weather wx;
        weatherIdx = (weatherIdx + 1) % 8;
        weatherByName(weathers[weatherIdx], wx);
        w.setWeather(wx);
      }
    }
    if (!shot && IsKeyPressed(KEY_G)) enhanced = !enhanced, showDash = !enhanced && bool(w.ego.dyn);
    if (IsKeyPressed(KEY_F1)) detailHud = !detailHud;
    if (IsKeyPressed(KEY_T)) showDash = !showDash;
    if (IsKeyPressed(KEY_S)) engineSound.on = !engineSound.on;
    if (IsKeyPressed(KEY_C)) camMode = (camMode + 1) % 4;
    if (IsKeyPressed(KEY_L)) overlay = !overlay;
    if (IsKeyPressed(KEY_V)) netView = !netView;
    if (IsKeyPressed(KEY_H) && haveNet) lookMode = (lookMode + 1) % 3;
    if (IsKeyPressed(KEY_SPACE)) paused = !paused;
    if (IsKeyPressed(KEY_EQUAL)) speedIdx = std::min(speedIdx + 1, 4);
    if (IsKeyPressed(KEY_MINUS)) speedIdx = std::max(speedIdx - 1, 0);
    if (IsKeyPressed(KEY_R) && !opts.replay && !saving) {
      int r = w.ego.rules;
      bool ext = w.ego.external;
      wheels = {};
      w.init(++seed, nNpc, nPed, true, r);
      w.ego.external = ext;
      camYaw = w.ego.car.yaw;
    }
    Cmd& mc = w.ego.manualCmd;
    mc.accel = IsKeyDown(KEY_UP) ? 2.5f : IsKeyDown(KEY_DOWN) ? -6.f : -0.3f;
    mc.steer = IsKeyDown(KEY_LEFT) ? 0.45f : IsKeyDown(KEY_RIGHT) ? -0.45f : 0.f;

    if (!paused && !shot && !replayOver) {
      acc += std::min(GetFrameTime(), 0.1f) * speeds[speedIdx];
      for (int n = 0; acc >= World::DT && n < 60; ++n) {
        step();
        acc -= World::DT;
      }
    }
    if (w.ego.dyn) {
      const Telemetry& t = w.ego.dyn.telemetry();
      engineSound.rpm = t.rpm, engineSound.speed = t.speed, engineSound.electric = t.electric;
      engineSound.load = t.electric ? t.engineTorque / 340.f : t.throttle;
      engineSound.cylinders = t.cylinders;
      if (paused || replayOver) engineSound.load = 0, engineSound.speed = 0;
    }
    if (shot) camMode = shotFrame / 3;  // screenshot mode: each camera in turn

    Vec2 cc = carCentre(w.ego.car);
    camYaw += wrapAngle(w.ego.car.yaw - camYaw) * (shot ? 1.f : 0.08f);
    Vec2 f = dirOf(camYaw);
    cam.up = {0, 1, 0};
    cam.fovy = 60;
    if (camMode == 0) {  // chase
      cam.position = V3(cc - f * 10.f, 4.2f);
      cam.target = V3(cc + f * 8.f, 1.2f);
    } else if (camMode == 1) {  // windscreen: the network's wide camera, at full resolution
      cam = windscreenCamera(w.ego.car, cam::WIDE_FOVY);
    } else if (camMode == 2) {  // top-down, north up
      cam.position = V3(cc, 130);
      cam.target = V3(cc, 0);
      cam.up = {0, 0, -1};
    } else {  // whole city
      float E = w.city.extent();
      cam.position = {E / 2 + 170, 210, -E / 2 + 230};
      cam.target = {E / 2, 0, -E / 2};
    }

    if (lookMode) {  // step 10: what it sees now, and where it looks for this output
      drv.look(w, rig, lookMode - 1, heat);
      overlayHeat(drv.rec.img, heat, 64 * 64, rgba);
      UpdateTexture(netTex, rgba);
      for (int i = 0; i < 64 * 64; ++i) {
        Color c = heatColor(heat[i]);
        heatRGBA[i * 4 + 0] = c.r, heatRGBA[i * 4 + 1] = c.g, heatRGBA[i * 4 + 2] = c.b;
        heatRGBA[i * 4 + 3] = uint8_t(std::pow(std::clamp(heat[i], 0.f, 1.f), 1.5f) * 220);
      }
      UpdateTexture(heatTex, heatRGBA);
    } else if (netView) {
      rig.capture(w, rgb);
      for (int i = 0; i < 64 * 64; ++i) {
        for (int c = 0; c < 3; ++c) rgba[i * 4 + c] = rgb[i * 3 + c];
        rgba[i * 4 + 3] = 255;
      }
      UpdateTexture(netTex, rgba);
    }

    BeginDrawing();
    ClearBackground(sightOf(w.weather).sky);
    BeginMode3D(cam);
    beginSight(w, cam.position);
    bool detail = enhanced && camMode == 0 && w.hasEgo;
    drawWorld(w, overlay, camMode != 1 && !detail, detail);
    endSight();
    if (detail) {
      studio::Pose pose{V3(cc, .55f), w.ego.car.yaw, 0, 0};
      const Telemetry* telemetry = nullptr;
      if (w.ego.dyn) pose = studio::pose(w.ego.dyn), telemetry = &w.ego.dyn.telemetry();
      body.car(pose, cam.position, wheels, telemetry, telemetry ? telemetry->steer : w.ego.car.steer, w.weather.daylight);
      body.draw();
    }
    if (showDash && camMode != 1) drawPath(w.ego.car);
    EndMode3D();
    if (w.weather.rain > 0) {  // rain across the window: streaks that change every frame
      int n = int(w.weather.rain * 500), frame = int(w.t / World::DT);
      for (int i = 0; i < n; ++i) {
        unsigned h = unsigned(i) * 2654435761u ^ unsigned(frame) * 40503u;
        h ^= h >> 15, h *= 2246822519u, h ^= h >> 13;
        int x = int(h % unsigned(GetScreenWidth())), y = int((h >> 12) % unsigned(GetScreenHeight()));
        DrawLine(x, y, x - 3, y + 18, Fade(hex(0xDDE6EE), 0.35f));
      }
    }
    if (lookMode && camMode == 1) heatOverWindscreen(heatTex);
    if (!enhanced || detailHud) hud(w, speeds[speedIdx], paused, camMode);
    else {
      static const char* views[] = {"chase","windscreen","overhead","city"};
      const char* driver = w.ego.manual ? "Manual" : w.ego.humanDriving ? "Takeover" : w.ego.external ? "Network" : "Rules";
      studio::compact(driver, views[camMode], w.weather.name.c_str(), w.ego.car.v, -1,
                      w.tracker.total(), speeds[speedIdx], paused, w.ego.dyn ? &w.ego.dyn.telemetry() : nullptr, false);
    }
    if (showDash && w.ego.dyn) dash(w.ego.dyn.telemetry(), w.weather);
    if (opts.replay)
      DrawText(TextFormat("REPLAY %s  %02d:%02d of %02d:%02d", replayOver ? "ended" : "", int(w.t / 60), int(w.t) % 60,
                          int(player.run.seconds() / 60), int(player.run.seconds()) % 60), GetScreenWidth() / 2 - 150, 14, 22, hex(0xFFC72C));
    else if (saving)
      DrawText("REC", GetScreenWidth() / 2 - 20, 14, 22, hex(0xFF6A5F));
    if (lookMode) {
      Cmd c = drv.command();
      netInset(netTex, TextFormat("%s saliency, net %+.2f %s", lookMode == 1 ? "steering" : "pedal",
                                  lookMode == 1 ? c.steer : c.accel, lookMode == 1 ? "rad" : "m/s2"));
    } else if (netView) {
      netInset(netTex, "network input, 64x64");
    }
    EndDrawing();

    if (shot && ++shotFrame % 3 == 0) {
      Image img = LoadImageFromScreen();
      std::string path = std::string(shot) + "-" + std::to_string(shotFrame / 3 - 1) + ".png";
      ExportImage(img, path.c_str());
      UnloadImage(img);
      if (shotFrame / 3 == 4) break;
    }
  }
  if (saving) {
    bool ok = recorder.run.save(opts.save);
    std::printf("%s %s: %.0f s of driving, %zu steps\n", ok ? "saved" : "could not save", opts.save, recorder.run.seconds(),
                recorder.run.steps.size());
  }
  if (csv) std::fclose(csv);
  if (sound) {
    StopAudioStream(voice);
    UnloadAudioStream(voice);
    CloseAudioDevice();
  }
  UnloadTexture(netTex);
  UnloadTexture(heatTex);
  unloadSight();
  rig.unload();
  CloseWindow();
  return 0;
}

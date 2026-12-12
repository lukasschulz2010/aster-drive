// `fsdsim play`: the recorded dataset as a flipbook, labels drawn on (guide step 7's check).
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <filesystem>
#include <string>
#include <vector>
#include "dataset.hpp"
#include "render.hpp"

namespace {
const Color ORANGE_C = {255, 149, 0, 255};

// A bar centred on zero: v in [lo, hi], positive to the right unless flip.
void centreBar(int x, int y, int w, float v, float lo, float hi, bool flip, Color col) {
  DrawRectangle(x, y, w, 18, Fade(WHITE, 0.12f));
  int zero = x + int(w * (flip ? hi : -lo) / (hi - lo));
  float k = std::clamp(v, lo, hi) / (hi - lo) * w * (flip ? -1 : 1);
  int a = std::min(zero, zero + int(k)), b = std::max(zero, zero + int(k));
  DrawRectangle(a, y, std::max(1, b - a), 18, col);
  DrawLine(zero, y - 3, zero, y + 21, WHITE);
}

void drawFrame(const std::vector<Record>& recs, int cur, const Texture2D& tex, const std::string& name, int playSpeed,
               bool paused) {
  const Record& r = recs[cur];
  const int S = 8, X = 24, Y = 24;
  DrawTexturePro(tex, {0, 0, 64, 64}, {(float)X, (float)Y, 64.f * S, 64.f * S}, {0, 0}, 0, WHITE);
  DrawLine(X, Y + 32 * S, X + 64 * S, Y + 32 * S, Fade(BLACK, 0.6f));
  DrawText("wide, ~120 deg", X + 6, Y + 6, 14, Fade(BLACK, 0.7f));
  DrawText("narrow, ~35 deg", X + 6, Y + 32 * S + 6, 14, Fade(BLACK, 0.7f));
  if (r.shove) DrawRectangleLinesEx({(float)X - 4, (float)Y - 4, 64.f * S + 8, 64.f * S + 8}, 4, ORANGE_C);

  // The label as an arrow on the wide image: where the rules wanted the wheels (x3 so it shows).
  Vector2 base = {X + 32.f * S, Y + 32.f * S - 8};
  float a = -r.steer * 3.f;
  Vector2 tip = {base.x + 110 * std::sin(a), base.y - 110 * std::cos(a)};
  DrawLineEx(base, tip, 5, r.shove ? ORANGE_C : Color{60, 230, 120, 255});
  DrawCircleV(tip, 7, r.shove ? ORANGE_C : Color{60, 230, 120, 255});

  static const char* turns[] = {"left", "straight", "right"};
  int px = 572, y = 28;
  const char* split = r.drive >= 2000 ? "FINAL RACE: should not exist" : r.drive >= 1000 ? "validation" : "training";
  DrawText(TextFormat("%s  (%s)", name.c_str(), split), px, y, 22, WHITE);
  y += 34;
  float tt = cur / RECORD_HZ;
  DrawText(TextFormat("frame %d / %d    %02d:%04.1f    x%d %s", cur + 1, (int)recs.size(), int(tt / 60),
                      std::fmod(tt, 60.f), playSpeed, paused ? "PAUSED" : ""),
           px, y, 18, Fade(WHITE, 0.8f));
  y += 40;
  DrawText(TextFormat("speed  %.1f mph", r.speed * 2.23694f), px, y, 22, WHITE);
  y += 30;
  DrawText(TextFormat("next turn  %s", turns[std::min<int>(r.turn, 2)]), px, y, 22, WHITE);
  y += 46;
  DrawText(TextFormat("steer label  %+.3f rad  (%s)", r.steer, r.steer > 0.005f ? "left" : r.steer < -0.005f ? "right" : "centre"),
           px, y, 18, WHITE);
  y += 26;
  centreBar(px, y, 500, r.steer, -0.62f, 0.62f, true, Color{60, 230, 120, 255});
  y += 40;
  DrawText(TextFormat("pedal label  %+.2f m/s2", r.pedal), px, y, 18, WHITE);
  y += 26;
  centreBar(px, y, 500, r.pedal, -8.f, 3.f, false, r.pedal < 0 ? Color{255, 80, 70, 255} : Color{90, 170, 255, 255});
  y += 46;
  if (r.shove) {
    DrawRectangle(px, y, 500, 64, Fade(ORANGE_C, 0.25f));
    DrawText(TextFormat("wheel shoved %s", r.shove > 0 ? "LEFT" : "RIGHT"), px + 12, y + 8, 22, ORANGE_C);
    DrawText(TextFormat("the label is what the rules wanted: steer %s", r.steer * r.shove < 0 ? "back" : "with it"),
             px + 12, y + 38, 16, WHITE);
  }

  // Timeline: 40 s of the steer label; orange bands are shoves (above the line: left, below: right).
  const int TX = 24, TY = 572, TW = 1072, TH = 140, span = 200;
  DrawRectangle(TX, TY, TW, TH, Fade(WHITE, 0.06f));
  DrawLine(TX, TY + TH / 2, TX + TW, TY + TH / 2, Fade(WHITE, 0.3f));
  auto fx = [&](int i) { return TX + (i - (cur - span)) * TW / (2 * span); };
  auto fy = [&](float s) { return TY + TH / 2 - std::clamp(s / 0.3f, -1.f, 1.f) * (TH / 2 - 4); };
  for (int i = std::max(0, cur - span); i < std::min((int)recs.size(), cur + span); ++i) {
    if (recs[i].shove)
      DrawRectangle(fx(i), recs[i].shove > 0 ? TY : TY + TH / 2, std::max(1, TW / (2 * span)), TH / 2, Fade(ORANGE_C, 0.35f));
    if (i + 1 < (int)recs.size())
      DrawLine(fx(i), (int)fy(recs[i].steer), fx(i + 1), (int)fy(recs[i + 1].steer), Color{60, 230, 120, 255});
  }
  DrawLine(fx(cur), TY, fx(cur), TY + TH, WHITE);
  DrawText("steer label, +/-0.3 rad (left up)   orange: shove (up = pushed left)", TX + 6, TY + 4, 14, Fade(WHITE, 0.7f));
  DrawText("Space pause   Left/Right step   Up/Down 10 s   - / = speed   J next shove   [ ] drive", 24,
           GetScreenHeight() - 26, 16, Fade(WHITE, 0.7f));
}
}  // namespace

int runPlay(const char* path, int from, const char* shot) {
  auto files = listDrives(path);
  if (files.empty()) {
    std::printf("no .rec files at %s\n", path);
    return 1;
  }
  int di = 0;
  std::vector<Record> recs;
  auto load = [&](int i) {
    di = (i + (int)files.size()) % (int)files.size();
    return loadDrive(files[di], recs) && !recs.empty();
  };
  if (!load(0)) return 1;

  SetTraceLogLevel(LOG_WARNING);
  InitWindow(1120, 760, "fsdsim play");
  SetTargetFPS(60);
  Image blank = GenImageColor(64, 64, BLACK);
  Texture2D tex = LoadTextureFromImage(blank);
  UnloadImage(blank);
  SetTextureFilter(tex, TEXTURE_FILTER_POINT);
  uint8_t rgba[64 * 64 * 4];

  const int speeds[] = {1, 2, 4, 8};
  int speedIdx = 0, cur = std::clamp(from, 0, (int)recs.size() - 1), frame = 0;
  bool paused = shot != nullptr;
  double acc = 0;
  auto nextShove = [&](int i) {
    for (int k = i + 1; k < (int)recs.size(); ++k)
      if (recs[k].shove && !recs[k - 1].shove) return k;
    return i;
  };
  // Screenshot mode: the middle of the first shove after --from, then --from itself.
  int shots[2] = {std::min((int)recs.size() - 1, nextShove(cur) + 5), cur};
  if (shot) cur = shots[0];

  while (!WindowShouldClose()) {
    if (IsKeyPressed(KEY_SPACE)) paused = !paused;
    if (IsKeyPressed(KEY_RIGHT) || IsKeyPressedRepeat(KEY_RIGHT)) cur++;
    if (IsKeyPressed(KEY_LEFT) || IsKeyPressedRepeat(KEY_LEFT)) cur--;
    if (IsKeyPressed(KEY_UP)) cur += 100;
    if (IsKeyPressed(KEY_DOWN)) cur -= 100;
    if (IsKeyPressed(KEY_EQUAL)) speedIdx = std::min(speedIdx + 1, 3);
    if (IsKeyPressed(KEY_MINUS)) speedIdx = std::max(speedIdx - 1, 0);
    if (IsKeyPressed(KEY_J)) cur = nextShove(cur);
    if (IsKeyPressed(KEY_RIGHT_BRACKET) && load(di + 1)) cur = 0;
    if (IsKeyPressed(KEY_LEFT_BRACKET) && load(di - 1)) cur = 0;
    if (!paused) {
      acc += GetFrameTime() * RECORD_HZ * speeds[speedIdx];
      while (acc >= 1) cur++, acc -= 1;
    }
    cur = std::clamp(cur, 0, (int)recs.size() - 1);

    const Record& r = recs[cur];
    for (int i = 0; i < 64 * 64; ++i) {
      for (int c = 0; c < 3; ++c) rgba[i * 4 + c] = r.img[i * 3 + c];
      rgba[i * 4 + 3] = 255;
    }
    UpdateTexture(tex, rgba);
    BeginDrawing();
    ClearBackground(Color{24, 26, 30, 255});
    drawFrame(recs, cur, tex, std::filesystem::path(files[di]).filename().string(), speeds[speedIdx], paused);
    EndDrawing();

    if (shot && ++frame % 3 == 0) {
      int k = frame / 3 - 1;
      Image img = LoadImageFromScreen();
      ExportImage(img, (std::string(shot) + "-" + std::to_string(k) + ".png").c_str());
      UnloadImage(img);
      if (k == 1) break;
      cur = shots[1];
    }
  }
  UnloadTexture(tex);
  CloseWindow();
  return 0;
}

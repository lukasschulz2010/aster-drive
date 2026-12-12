// Guide step 10: "When it misbehaves, ask where it is looking before guessing why."
// The network drives; the first time each situation below comes up while it has the wheel,
// this saves what it saw with its steering and pedal saliency, one row per situation.
#include <algorithm>
#include <cstdio>
#include <string>
#include <vector>
#include "heat.hpp"
#include "netdrive.hpp"

namespace {
constexpr int N = Net<float>::IMG * Net<float>::IMG;

struct Shot {
  const char* name = "";
  const char* what = "";
  bool got = false;
  int seed = 0;
  double t = 0, dist = 0;
  Record rec{};
  Cmd cmd;
  float pedalIfMoving = 0;  // stopped shots: same picture, speed input set to 10 mph
  int flipPx[2] = {-1, -1}, flipMax = 0;  // light shots: pixels (wide, narrow) that change with the light
  float heat[2][N];
};

// Can the cameras see this light at all from here? Render the same moment at a time on the
// signal clock when the light shows the other colour (red <-> green) and count the 64x64 pixels
// that change by more than 8 of 255 in any channel. Everything else in the frame stays put;
// only signal heads (this one, and any other in view) change.
uint8_t flipA[N * 3], flipB[N * 3];  // the last flip's two frames: as it is, and flipped

void lightFlip(const World& w, CameraRig& rig, int lane, int px[2], int& maxd) {
  Light now = w.city.lightAt(lane, w.t), want = now == Light::Red ? Light::Green : Light::Red;
  World alt = w;
  for (double dt = 0.5; dt < Signal::CYCLE; dt += 0.5)
    if (w.city.lightAt(lane, w.t + dt) == want) {
      alt.t = w.t + dt;
      break;
    }
  uint8_t *a = flipA, *b = flipB;
  rig.capture(w, a);
  rig.capture(alt, b);
  px[0] = px[1] = 0, maxd = 0;
  for (int i = 0; i < N; ++i) {
    int d = 0;
    for (int c = 0; c < 3; ++c) d = std::max(d, std::abs(int(a[i * 3 + c]) - int(b[i * 3 + c])));
    if (d > 8) ++px[i / (N / 2)];
    maxd = std::max(maxd, d);
  }
}

void drawPanel(Image& img, int x0, int y0, int S, const uint8_t* rgba) {
  for (int y = 0; y < 64; ++y)
    for (int x = 0; x < 64; ++x) {
      const uint8_t* p = &rgba[(y * 64 + x) * 4];
      ImageDrawRectangle(&img, x0 + x * S, y0 + y * S, S, S, Color{p[0], p[1], p[2], 255});
    }
  ImageDrawLine(&img, x0, y0 + 32 * S, x0 + 64 * S, y0 + 32 * S, Fade(WHITE, 0.35f));
}
}  // namespace

int runSaliency(const char* ckpt, int seedA, int seedB, float minutes, const char* out, int nNpc, int nPed,
                int samples, bool stats) {
  CameraRig rig;
  rig.open("fsdsim saliency");
  NetDriver drv;
  if (!drv.load(ckpt)) {
    std::printf("can't load checkpoint %s\n", ckpt);
    rig.close();
    return 1;
  }
  const char* what[][2] = {
      {"green light", "driving through a green"},
      {"red light", "a red light ahead"},
      {"left turn", "halfway round a left turn"},
      {"stopped at green", "first at the line, green for 3 s, not moving"},
  };
  const int K = sizeof what / sizeof what[0];
  static Shot shots[K];
  for (int i = 0; i < K; ++i) shots[i].name = what[i][0], shots[i].what = what[i][1];
  auto missing = [&] { return std::count_if(shots, shots + K, [](const Shot& s) { return !s.got; }); };

  // --stats: every step the network spends stopped first at the line, by light, with what it
  // asks the pedal for, and what it would ask if the speed input said 10 mph.
  struct Tally { long n = 0, go = 0; double pedal = 0, pedalIfMoving = 0; } atRed, atGreen;
  Record moving{};
  for (int sd = seedA; sd <= seedB && (missing() || stats); ++sd) {
    World w;
    w.init(sd, nNpc, nPed, true, 6);
    w.ego.external = true;
    float greenStill = 0;
    const int steps = int(minutes * 60 / World::DT);
    for (int i = 0; i < steps && (missing() || stats); ++i) {
      if (w.tracker.expertDriving(w.t)) {  // the "human" has the wheel: nothing to learn here
        greenStill = 0;
        drv.watch(w, rig);
        w.step();
        continue;
      }
      w.ego.externalCmd = drv.decide(w, rig);
      const Route& R = w.ego.route;
      double front = w.ego.s + spec::FRONT_OFFSET;
      int k = R.indexAt(front);
      const Lane& L = w.city.lanes[R.lanes[k]];
      float v = w.ego.car.v;
      int want = -1;
      double d = 0;
      if (!L.connector && L.signal >= 0) {
        d = R.start[k] + L.length - front;  // front bumper to the stop line
        Light li = w.city.lightAt(R.lanes[k], w.t);
        greenStill = (li == Light::Green && v < 0.3f && d < 6) ? greenStill + World::DT : 0;
        if (li == Light::Green && v > 6 && d > 8 && d < 25) want = 0;
        if (li == Light::Red && v > 3 && d > 8 && d < 30) want = 1;
        if (greenStill >= 3) want = 3;
        Tally* t = v < 0.3f && d < 6 ? (li == Light::Red ? &atRed : greenStill >= 1 ? &atGreen : nullptr) : nullptr;
        if (stats && t) {
          float p = drv.command().accel;
          moving = drv.rec;
          moving.speed = 10 / 2.23694f;
          drv.setInput(moving);
          drv.net.forward();
          ++t->n, t->go += p > 0.5f, t->pedal += p;
          t->pedalIfMoving += drv.net.out()[1] * Net<float>::PEDAL_SCALE;
          drv.setInput(drv.rec);
          drv.net.forward();
        }
      } else {
        greenStill = 0;
        double into = front - R.start[k];
        if (L.connector && L.turn == LEFT && into > 0.35 * L.length && into < 0.6 * L.length) want = 2;
      }
      if (want >= 0 && !shots[want].got) {
        Shot& s = shots[want];
        s.got = true, s.seed = sd, s.t = w.t, s.dist = d;
        s.rec = drv.rec;
        s.cmd = drv.command();
        for (int o = 0; o < 2; ++o) {  // the forward pass decide() ran is still there
          saliency(drv.net, o, s.heat[o], samples);
          if (samples > 1) blurHeat(s.heat[o]);
          normaliseHeat(s.heat[o], N);
        }
        if (want == 3) {  // inertia test: is it the speed input that keeps it parked?
          Record moving = drv.rec;
          moving.speed = 10 / 2.23694f;
          drv.setInput(moving);
          drv.net.forward();
          s.pedalIfMoving = drv.net.out()[1] * Net<float>::PEDAL_SCALE;
          drv.setInput(drv.rec);
          drv.net.forward();
        }
        std::printf("%-17s city %d at %d:%02d\n", s.name, sd, int(w.t) / 60, int(w.t) % 60);
        if (want == 3)
          std::printf("%-17s pedal %+.2f m/s2 at 0 mph; same picture at 10 mph: %+.2f\n", "", s.cmd.accel, s.pedalIfMoving);
        if (want == 1 || want == 3) {
          lightFlip(w, rig, R.lanes[k], s.flipPx, s.flipMax);
          std::printf("%-17s %.0f m from the line, flip the light: %d wide + %d narrow pixels change, by up to %d/255\n",
                      "", d, s.flipPx[0], s.flipPx[1], s.flipMax);
        }
      }
      w.step();
    }
  }

  if (stats) {
    std::printf("\nstopped first at the line while the network drove (steps of 50 ms):\n");
    std::printf("%-22s %7s %12s %14s %22s\n", "light", "steps", "mean pedal", "asks to go", "mean pedal if 10 mph");
    for (auto [name, t] : {std::pair{"red", &atRed}, std::pair{"green for 1 s or more", &atGreen}})
      if (t->n)
        std::printf("%-22s %7ld %+11.2f %13.0f%% %+21.2f\n", name, t->n, t->pedal / t->n, 100.0 * t->go / t->n,
                    t->pedalIfMoving / t->n);
    std::printf("(asks to go: pedal above +0.5 m/s2)\n\n");
  }

  const int S = 4, P = 64 * S, gap = 16, W = gap + 3 * (P + gap), rowH = 30 + P + 74;
  Image img = GenImageColor(W, 56 + K * rowH, Color{24, 26, 30, 255});
  ImageDrawText(&img, TextFormat("where %s looks (%s)", ckpt,
                                 samples > 1 ? TextFormat("%d noisy copies, 3x3 blur", samples) : "plain gradient"),
                gap, 12, 20, WHITE);
  const char* heads[] = {"what it saw (wide over narrow)", "steering saliency", "pedal saliency"};
  for (int c = 0; c < 3; ++c) ImageDrawText(&img, heads[c], gap + c * (P + gap), 38, 10, Fade(WHITE, 0.7f));
  static const char* turns[] = {"left", "straight", "right"};
  uint8_t rgba[N * 4];
  for (int r = 0; r < K; ++r) {
    const Shot& s = shots[r];
    int y = 56 + r * rowH;
    if (!s.got) {
      ImageDrawText(&img, TextFormat("%s: didn't come up while the network drove", s.name), gap, y + 6, 20, Fade(WHITE, 0.6f));
      continue;
    }
    ImageDrawText(&img, TextFormat("%s: %s", s.name, s.what), gap, y + 6, 20, WHITE);
    for (int i = 0; i < N; ++i) {
      for (int c = 0; c < 3; ++c) rgba[i * 4 + c] = s.rec.img[i * 3 + c];
      rgba[i * 4 + 3] = 255;
    }
    drawPanel(img, gap, y + 30, S, rgba);
    for (int o = 0; o < 2; ++o) {
      overlayHeat(s.rec.img, s.heat[o], N, rgba);
      drawPanel(img, gap + (o + 1) * (P + gap), y + 30, S, rgba);
    }
    int ty = y + 30 + P + 8;
    ImageDrawText(&img, TextFormat("city %d at %d:%02d, %.0f mph, next turn %s%s", s.seed, int(s.t) / 60, int(s.t) % 60,
                                   s.rec.speed * 2.23694f, turns[s.rec.turn],
                                   s.dist > 0 ? TextFormat(", stop line %.0f m ahead", s.dist) : ""),
                  gap, ty, 20, Fade(WHITE, 0.8f));
    ImageDrawText(&img, TextFormat("network: steer %+.3f rad, pedal %+.2f m/s2%s", s.cmd.steer, s.cmd.accel,
                                   r == 3 ? TextFormat("; told it's doing 10 mph: %+.2f", s.pedalIfMoving) : ""),
                  gap, ty + 22, 20, Fade(WHITE, 0.8f));
    if (s.flipPx[0] >= 0)
      ImageDrawText(&img, TextFormat("flip the light red<->green: %d wide + %d narrow pixels change", s.flipPx[0], s.flipPx[1]),
                    gap, ty + 44, 20, hex(0xFFC72C));
  }
  bool ok = ExportImage(img, out);
  UnloadImage(img);
  rig.close();
  std::printf("%s %s\n", ok ? "wrote" : "couldn't write", out);
  return ok ? 0 : 1;
}

// Can a driver at this light see it, all the way to the line? The rules drive cities
// seedA..seedB. On each signalised approach, the first moment the front bumper is in each
// distance band, the light is flipped red <-> green (lightFlip) and the changed pixels are
// counted. Cars ahead can hide it; that's part of the answer. out: the first car stopped at
// the line, its 64x64 input as it is and with the light flipped.
int runLightCheck(int seedA, int seedB, float minutes, const char* out, int nNpc, int nPed) {
  CameraRig rig;
  rig.open("fsdsim lightcheck");
  const float edge[] = {0, 2, 5, 10, 20, 30, 40};
  constexpr int B = 6;
  std::vector<int> wide[B], narrow[B];
  bool saved = false;
  static uint8_t keep[2][N * 3];
  Light keptAs = Light::Red;
  int keptPx = 0, keptSeed = 0;
  for (int sd = seedA; sd <= seedB; ++sd) {
    World w;
    w.init(sd, nNpc, nPed, true, 6);
    int lane = -1;
    bool done[B] = {};
    const int steps = int(minutes * 60 / World::DT);
    for (int i = 0; i < steps; ++i) {
      const Route& R = w.ego.route;
      double front = w.ego.s + spec::FRONT_OFFSET;
      int k = R.indexAt(front);
      const Lane& L = w.city.lanes[R.lanes[k]];
      if (!L.connector && L.signal >= 0) {
        if (R.lanes[k] != lane) lane = R.lanes[k], std::fill(done, done + B, false);
        double d = R.start[k] + L.length - front;
        for (int b = 0; b < B; ++b)
          if (!done[b] && d >= edge[b] && d < edge[b + 1]) {
            done[b] = true;
            int px[2], mx;
            lightFlip(w, rig, lane, px, mx);
            wide[b].push_back(px[0]), narrow[b].push_back(px[1]);
          }
        if (!saved && d < 2 && w.ego.car.v < 0.3f && w.city.lightAt(lane, w.t) == Light::Red) {
          int px[2], mx;
          lightFlip(w, rig, lane, px, mx);
          saved = true, keptAs = Light::Red, keptPx = px[1], keptSeed = sd;
          std::copy(flipA, flipA + N * 3, keep[0]), std::copy(flipB, flipB + N * 3, keep[1]);
        }
      }
      w.step();
    }
  }

  auto pct = [](std::vector<int> v, double q) {
    std::sort(v.begin(), v.end());
    return v.empty() ? 0 : v[std::min(v.size() - 1, size_t(q * v.size()))];
  };
  std::printf("flip the light red <-> green; pixels of the 64x64 input that change (narrow camera, wide camera)\n");
  std::printf("%-16s %10s %16s %15s %14s\n", "to the line", "approaches", "narrow: median", "narrow: 10th %", "wide: median");
  for (int b = B - 1; b >= 0; --b) {
    long seen = std::count_if(narrow[b].begin(), narrow[b].end(), [](int n) { return n >= 4; });
    std::printf("%2.0f-%2.0f m %17zu %16d %15d %14d   %3.0f%% show 4+ narrow pixels\n", edge[b], edge[b + 1],
                narrow[b].size(), pct(narrow[b], 0.5), pct(narrow[b], 0.1), pct(wide[b], 0.5),
                narrow[b].empty() ? 0.0 : 100.0 * seen / narrow[b].size());
  }

  bool ok = true;
  if (out && saved) {
    const int S = 5, P = 64 * S, gap = 16;
    Image img = GenImageColor(gap + 2 * (P + gap), 52 + P + 40, Color{24, 26, 30, 255});
    ImageDrawText(&img, TextFormat("stopped at the line, city %d: the same moment, light flipped", keptSeed), gap, 12, 20,
                  WHITE);
    const bool redFirst = keptAs == Light::Red;
    uint8_t rgba[N * 4];
    for (int c = 0; c < 2; ++c) {
      const uint8_t* src = keep[redFirst ? c : 1 - c];
      for (int i = 0; i < N; ++i) {
        for (int j = 0; j < 3; ++j) rgba[i * 4 + j] = src[i * 3 + j];
        rgba[i * 4 + 3] = 255;
      }
      drawPanel(img, gap + c * (P + gap), 44, S, rgba);
      ImageDrawText(&img, c == 0 ? "red" : "green", gap + c * (P + gap), 44 + P + 10, 20, Fade(WHITE, 0.8f));
    }
    ImageDrawText(&img, TextFormat("%d narrow pixels differ", keptPx), gap + P + gap + 90, 44 + P + 10, 20, hex(0xFFC72C));
    ok = ExportImage(img, out);
    UnloadImage(img);
    std::printf("%s %s\n", ok ? "wrote" : "couldn't write", out);
  }
  rig.close();
  return ok ? 0 : 1;
}

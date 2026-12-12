#pragma once
// Step 9: the network at the wheel. Needs a raylib context for the cameras.
#include <algorithm>
#include <cmath>
#include <cstring>
#include <deque>
#include <string>
#include "course_render.hpp"
#include "dataset.hpp"
#include "net.hpp"
#include "render.hpp"
#include "saliency.hpp"

struct NetDriver {
  Net<float> net;
  Record rec{};
  bool load(const std::string& path) {
    if (!net.load(path)) return false;  // takes the checkpoint's frame count
    net.resize(1);
    hist.clear();
    return true;
  }
  bool twoFrame() const { return net.frames > 1; }
  bool hadPast() const { return havePast; }  // did the last see() find the frame from 0.3 s ago?
  // Look through both cameras and run the network, exactly as the recorded frames were made.
  // A two-frame net also gets the capture from net.gap / 10 s ago, as training paired each
  // record with the one `gap` records before it.
  void see(const World& w, CameraRig& rig) {
    rig.capture(w, rec.img);
    rec.speed = w.ego.car.v;
    rec.turn = (uint8_t)w.nextTurn();
    remember(w.t);
    setInput(rec);
    net.forward();
  }
  // The network rests while the "human" drives, but a two-frame net needs to have seen the
  // moment 0.3 s before it takes the wheel back. Call this instead of decide() during a
  // takeover; it captures only in the takeover's last 0.36 s. True if it captured (into rec.img).
  bool watch(const World& w, CameraRig& rig) {
    if (!twoFrame() || w.tracker.expertUntil - w.t > lookBack() + 0.06) return false;
    rig.capture(w, rec.img);
    remember(w.t);
    return true;
  }
  // Fill the input with r and the earlier frame the last see() found ("what if" variants of it).
  void setInput(const Record& r) { net.setSample(0, r, havePast ? past : nullptr); }
  // Step 10: what it sees now (in rec.img) and where it looks for out (0 steer, 1 pedal),
  // as 64x64 heat scaled to 0..1. samples > 1 smooths it (SmoothGrad).
  void look(const World& w, CameraRig& rig, int out, float* heat, int samples = 8) {
    see(w, rig);
    saliency(net, out, heat, samples);
    blurHeat(heat);
    normaliseHeat(heat, Net<float>::IMG * Net<float>::IMG);
  }
  Cmd command() const {
    Cmd c;
    c.steer = net.out()[0] * Net<float>::STEER_SCALE;
    c.accel = std::clamp(net.out()[1] * Net<float>::PEDAL_SCALE, -8.f, 3.f);
    return c;
  }
  Cmd decide(const World& w, CameraRig& rig) {
    see(w, rig);
    return command();
  }
  // The same on a generated course. There are no junctions: the turn input is "straight".
  void see(const CourseWorld& w, CameraRig& rig, CourseScene& scene) {
    captureCourse(rig, w, scene, rec.img);
    rec.speed = w.car.v;
    rec.turn = 1;
    remember(w.t);
    setInput(rec);
    net.forward();
  }
  Cmd decide(const CourseWorld& w, CameraRig& rig, CourseScene& scene) {
    see(w, rig, scene);
    return command();
  }
  bool watch(const CourseWorld& w, CameraRig& rig, CourseScene& scene) {
    if (!twoFrame() || w.expertUntil - w.t > lookBack() + 0.06) return false;
    captureCourse(rig, w, scene, rec.img);
    remember(w.t);
    return true;
  }

 private:
  struct Shot {
    double t;
    uint8_t img[Net<float>::FRAME];
  };
  std::deque<Shot> hist;  // recent captures, oldest first (two-frame nets only)
  uint8_t past[Net<float>::FRAME];
  bool havePast = false;
  double lookBack() const { return net.gap / double(RECORD_HZ); }
  // Keep rec.img as the capture at time t, and find the one lookBack() earlier (to within half
  // a 50 ms step). None (at the start, or after the rules drove for a while): havePast stays
  // false and the frame stands in for itself, as at the start of a recorded drive.
  void remember(double t) {
    havePast = false;
    if (!twoFrame()) return;
    if (!hist.empty() && hist.back().t > t + 1e-9) hist.clear();     // a new world: time went back
    if (!hist.empty() && hist.back().t > t - 1e-9) hist.pop_back();  // the same moment again
    const double want = t - lookBack();
    for (const Shot& s : hist)
      if (std::abs(s.t - want) < 0.026) {
        std::memcpy(past, s.img, sizeof past);
        havePast = true;
        break;
      }
    while (!hist.empty() && hist.front().t < want - 0.1) hist.pop_front();
    hist.emplace_back();
    hist.back().t = t;
    std::memcpy(hist.back().img, rec.img, sizeof rec.img);
  }
};

#pragma once
// Engine sound made from engine speed and load, sample by sample. No recordings.
//
// Petrol: a four-stroke fires each cylinder once every two turns, so the exhaust pulses at
// f = rpm / 60 x cylinders / 2 (100 Hz for four cylinders at 3000 rpm). The sound is a sum of
// harmonics of the engine cycle (rpm / 120): the firing frequency and its multiples carry
// most of it, the half-orders between them give it its roughness. More load makes it louder
// and brighter (the upper harmonics fall away more slowly), with a little intake noise.
// Electric: no firing, a motor whine at the rotor's electrical frequency (rpm / 60 x 4 pole
// pairs) and its gear mesh, louder with torque. Both get road and wind noise with speed.
#include <atomic>
#include <cmath>
#include <cstdint>

struct EngineSound {
  // Written by the simulation, read by the audio thread.
  std::atomic<float> rpm{800}, load{0}, speed{0};
  std::atomic<int> cylinders{4};
  std::atomic<bool> electric{false}, on{true};

  // Fill `frames` mono samples in -1..1.
  void render(float* out, int frames, int rate) {
    const float PI2 = 6.28318530718f;
    const float rpmT = rpm.load(), loadT = std::fmin(1.f, std::fmax(-0.3f, load.load())), v = std::fabs(speed.load());
    const int cyl = cylinders.load();
    const bool ev = electric.load(), audible = on.load();
    for (int i = 0; i < frames; ++i) {
      // Glide to the targets: a step in pitch or loudness would click.
      rpmNow += (rpmT - rpmNow) * (1.f / (0.03f * rate));
      loadNow += (loadT - loadNow) * (1.f / (0.05f * rate));
      float s = 0;
      if (!ev) {
        phase += PI2 * (rpmNow / 120.f) / rate;  // one turn of `phase` per engine cycle (two revolutions)
        if (phase > PI2 * 64) phase -= PI2 * 64;
        const float pull = std::fmax(0.f, loadNow);
        const float fall = 1.6f - 0.8f * pull;   // how fast the firing harmonics die away
        for (int k = 1; k <= 8; ++k) {           // firing frequency and its multiples
          float f = k * cyl * rpmNow / 120.f;
          if (f > 0.45f * rate) break;
          s += std::sin(k * cyl * phase + 0.7f * k) / std::pow((float)k, fall);
        }
        for (int k = 1; k < 2 * cyl; ++k)         // half-orders: uneven pulses, mechanical roughness
          if (k % cyl) s += 0.12f * std::sin(k * phase + 1.3f * k);
        s *= 0.16f + 0.34f * pull;
        s += (0.01f + 0.05f * pull) * lowpassed(intake, white(), 0.25f);  // intake and exhaust hiss
      } else {
        phase += PI2 * (rpmNow / 60.f * 4) / rate;
        if (phase > PI2 * 64) phase -= PI2 * 64;
        const float torque = std::fabs(loadNow);
        s = (0.02f + 0.10f * torque) * (std::sin(phase) + 0.35f * std::sin(2 * phase) + 0.2f * std::sin(6 * phase));
      }
      float road = std::fmin(1.f, v / 40.f);
      s += 0.22f * road * lowpassed(tyres, white(), 0.04f + 0.10f * road);  // tyre roar, then wind
      out[i] = audible ? std::tanh(1.4f * s) : 0;
    }
  }

 private:
  float phase = 0, rpmNow = 800, loadNow = 0, intake = 0, tyres = 0;
  uint32_t seed = 0x2545F491u;
  float white() {
    seed ^= seed << 13, seed ^= seed >> 17, seed ^= seed << 5;
    return (seed & 0xFFFFFF) / 8388608.f - 1.f;
  }
  static float lowpassed(float& state, float in, float k) { return state += k * (in - state); }
};

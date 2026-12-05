#include <BLEDevice.h>
#include <BLEUtils.h>
#include <BLEScan.h>
#include <BLEAdvertisedDevice.h>

// Demo replay: two made-up 20-minute nap tests, generated one second at a time and fed
// through the same screening engine as the live sensors. Clearly labelled as synthetic.
//   HEALTHY      falls asleep after ~13 min, light then deep sleep, no REM within 15 min
//   NARCOLEPSY   cataplexy-like event at ~45 s, asleep after ~2.5 min, REM-like at ~6 min
// Plain C++ (no Arduino calls) so it can be unit-tested on a PC.
#pragma once
#include <stdint.h>
#include <math.h>
#include "screening.h"

namespace nb {

enum class Scenario : uint8_t { Healthy = 0, Narcolepsy = 1 };

class ScenarioPlayer {
 public:
  void start(Scenario s) { sc_ = s; t_ = 0; seed_ = s == Scenario::Healthy ? 12345u : 67890u; hr_ = 0; temp_ = 33.0f; running_ = true; }
  void stop() { running_ = false; }
  bool running() const { return running_; }
  Scenario scenario() const { return sc_; }
  uint32_t seconds() const { return t_; }
  uint32_t length() const { return sc_ == Scenario::Healthy ? 1750u : 1100u; }

  // Next simulated second. Also returns the values for the normal 9-byte packet.
  ScreenInput next() {
    Seg g = segment(t_);
    // HR glides toward the segment target (ramps between targets inside a segment)
    const float target = g.hrA + (g.hrB - g.hrA) * fminf(1.0f, (float)(t_ - g.t0) / fmaxf(1.0f, (float)(g.t1 - g.t0)));
    if (hr_ == 0) hr_ = target;
    hr_ += 0.15f * (target - hr_);
    float hr = hr_ + g.hrWobble * sinf(t_ / 3.0f) + noise(0.6f);
    int mv = (int)lroundf(fmaxf(0.0f, g.move + noise(g.moveNoise)));
    if (g.fidgetEvery && (t_ % g.fidgetEvery) == 7) mv = 22;           // an occasional fidget
    const float gsr = g.gsr + g.gsrStorm * fabsf(sinf(t_ / 7.0f)) + noise(0.02f);
    temp_ += 0.002f * (g.temp - temp_);
    ScreenInput in{(int)lroundf(hr), g.rmssd + noise(3.0f), mv > 100 ? 100 : mv, true, gsr, temp_ + noise(0.03f)};
    if (++t_ >= length()) running_ = false;
    return in;
  }

 private:
  struct Seg { uint32_t t0, t1; float hrA, hrB, hrWobble, move, moveNoise; uint32_t fidgetEvery; float gsr, gsrStorm, temp, rmssd; };

  Seg segment(uint32_t t) const {
    //            t0    t1    hrA   hrB  wobble move  noise fidget gsr  storm  temp  rmssd
    static const Seg healthy[] = {
        {0,     600,  72,   72,   0.8f, 5,    3,    90,    4.0f, 0.0f, 33.0f, 35},   // awake, lying down
        {600,   780,  72,   64,   0.6f, 1,    1,    0,     3.8f, 0.0f, 33.4f, 40},   // drowsy
        {780,   1080, 63,   63,   0.5f, 0.5f, 0.8f, 0,     3.4f, 0.0f, 33.8f, 45},   // light sleep
        {1080,  1750, 58,   58,   0.4f, 0.3f, 0.6f, 0,     3.0f, 0.4f, 34.2f, 60},   // deep sleep, sweat "storms"
    };
    static const Seg narco[] = {
        {0,     40,   74,   74,   0.8f, 6,    3,    0,     4.0f, 0.0f, 33.0f, 35},   // awake, lying down
        {40,    45,   76,   76,   1.0f, 45,   10,   0,     4.2f, 0.0f, 33.0f, 30},   // laughing
        {45,    65,   77,   77,   0.8f, 0.5f, 0.8f, 0,     4.5f, 0.0f, 33.0f, 30},   // sudden limpness, HR stays up
        {65,    90,   75,   75,   0.8f, 8,    3,    0,     4.2f, 0.0f, 33.0f, 35},   // awake again
        {90,    150,  74,   66,   0.6f, 1,    1,    0,     3.9f, 0.0f, 33.5f, 40},   // drowsy, fast
        {150,   360,  64,   64,   0.5f, 0.5f, 0.8f, 0,     3.5f, 0.0f, 33.9f, 45},   // light sleep
        {360,   570,  68,   68,   4.5f, 0.8f, 1.0f, 0,     3.2f, 0.0f, 34.1f, 30},   // REM-like: HR swings, still, flat GSR
        {570,   600,  72,   72,   1.0f, 15,   5,    0,     3.6f, 0.0f, 34.0f, 35},   // brief arousal
        {600,   1100, 61,   61,   0.4f, 0.3f, 0.6f, 0,     3.1f, 0.0f, 34.2f, 55},   // light / deep sleep
    };
    const Seg* s = sc_ == Scenario::Healthy ? healthy : narco;
    const int n = sc_ == Scenario::Healthy ? 4 : 9;
    for (int i = 0; i < n; ++i) if (t < s[i].t1) return s[i];
    return s[n - 1];
  }

  float noise(float a) {                     // deterministic, so every demo run is identical
    seed_ = seed_ * 1664525u + 1013904223u;
    return a * (((seed_ >> 8) & 0xFFFF) / 32767.5f - 1.0f);
  }

  Scenario sc_ = Scenario::Healthy;
  uint32_t t_ = 0, seed_ = 1;
  float hr_ = 0, temp_ = 33.0f;
  bool running_ = false;
};

}  // namespace nb

// Heart rate from the MAX30102 IR signal (fed inverted, so each heartbeat is a peak).
// v2, tested on the wrist: 0.5-4 Hz band-pass (two biquads), peak detection at 40 % of the
// recent peak size with a 300 ms refractory period, median of the last 5 beat intervals,
// rejection of intervals more than 25 % off that median, and a signal-quality check:
// a heart rate is only reported while the beats are regular, the pulse is big enough
// and not so big that it can only be movement. Also keeps RMSSD (beat-to-beat variability).
// Plain C++ (no Arduino calls) so it can be unit-tested on a PC.
#pragma once
#include <stdint.h>
#include <math.h>

class HeartRateDetector {
 public:
  enum class Quality : uint8_t { NoSignal = 0, Searching = 1, Weak = 2, Noisy = 3, Good = 4 };

  // minAmplitude: smallest accepted pulse (filtered raw counts). timeoutMs: no beat this long -> 0.
  HeartRateDetector(int minBpm, int maxBpm, float minAmplitude, uint32_t timeoutMs, float sampleHz = 100.0f)
      : minIbi_(60000u / maxBpm), maxIbi_(60000u / minBpm), minAmp_(minAmplitude), timeout_(timeoutMs), fs_(sampleHz) {
    hp_.design(0.5f, true, fs_);
    lp_.design(4.0f, false, fs_);
  }

  // Call after the LED brightness changes or contact returns: the filter restarts and
  // beats are ignored for 1.5 s while it settles.
  void restart(uint32_t nowMs) {
    start_ = 0; hp_.reset(); lp_.reset(); settleUntil_ = nowMs + 1500; prev1_ = prev2_ = 0; clearBeats();
  }

  // One sample at ~100 Hz; v = -IR (inverted).
  void addSample(float v, uint32_t nowMs) {
    dc_ = (dc_ == 0) ? v : dc_ + 0.01f * (v - dc_);
    if (start_ == 0) start_ = v;
    const float y = lp_.run(hp_.run(v - start_));

    const bool settling = (int32_t)(nowMs - settleUntil_) < 0;
    env_ = fabsf(y) > env_ ? fabsf(y) : env_ * 0.995f;             // recent swing, any cause (~2 s memory)
    if (!settling && prev1_ > prev2_ && prev1_ >= y && prev1_ > 0) {
      const uint32_t gap = nowMs - 10 - lastBeat_;                 // the peak was the previous sample
      const bool artifact = peakAvg_ > 0 && prev1_ > 3.0f * peakAvg_ && n_ >= 3;   // movement, not a beat
      if (!artifact && prev1_ > 0.4f * peakAvg_ && (lastBeat_ == 0 || gap >= minIbi_)) {
        if (lastBeat_ && gap <= maxIbi_) {
          const bool ok = n_ < 3 || fabsf((float)gap - median()) < 0.25f * median();
          if (ok) { push(gap); rejects_ = 0; }
          else if (++rejects_ >= 3) clearBeats();                  // rhythm lost: start over
        }
        lastBeat_ = nowMs - 10;
        peakAvg_ = (peakAvg_ == 0) ? prev1_ : 0.8f * peakAvg_ + 0.2f * prev1_;
      }
    }
    // Forget the pulse size quickly when no beat has been accepted for 2 s (after movement).
    peakAvg_ *= (lastBeat_ && nowMs - lastBeat_ > 2000) ? 0.99f : 0.999f;
    if (lastBeat_ && nowMs - lastBeat_ > timeout_) { n_ = 0; hrvN_ = 0; }
    prev2_ = prev1_; prev1_ = y;
  }

  Quality quality(uint32_t nowMs) const {
    if (dc_ == 0) return Quality::NoSignal;
    const float pi = perfusionIndex();
    if (pi > 2.0f || (peakAvg_ > 0 && env_ > 3.0f * peakAvg_)) return Quality::Noisy;   // movement
    if (pi < 0.02f || peakAvg_ < minAmp_) return Quality::Weak;
    if (n_ < 3 || nowMs - lastBeat_ > timeout_) return Quality::Searching;
    return spread() > 0.15f ? Quality::Noisy : Quality::Good;
  }

  // Heart rate in bpm while the signal quality is good, otherwise 0.
  int bpm(uint32_t nowMs) const {
    if (quality(nowMs) != Quality::Good) return 0;
    return (int)lroundf(60000.0f / median());
  }

  float amplitude() const { return peakAvg_; }
  float dcLevel() const { return fabsf(dc_); }
  float perfusionIndex() const { return dc_ != 0 ? 2.0f * peakAvg_ / fabsf(dc_) * 100.0f : 0; }   // %

  // RMSSD in ms over the last (up to) 16 accepted beat intervals; 0 until 6 are in.
  float rmssd() const {
    if (hrvN_ < 6) return 0;
    float sum = 0; int n = 0;
    const int first = (hrvPos_ - hrvN_ + HRV_N) % HRV_N;
    for (int k = 1; k < hrvN_; ++k) {
      const float d = (float)hrv_[(first + k) % HRV_N] - (float)hrv_[(first + k - 1) % HRV_N];
      sum += d * d; ++n;
    }
    return sqrtf(sum / n);
  }
  uint32_t lastIbi() const { return lastIbi_; }

 private:
  struct Biquad {
    float b0 = 1, b1 = 0, b2 = 0, a1 = 0, a2 = 0, z1 = 0, z2 = 0;
    void design(float fc, bool highPass, float fs) {
      const float w = 2.0f * 3.14159265f * fc / fs, c = cosf(w), s = sinf(w), al = s / (2.0f * 0.7071f), a0 = 1 + al;
      if (highPass) { b0 = (1 + c) / 2 / a0; b1 = -(1 + c) / a0; } else { b0 = (1 - c) / 2 / a0; b1 = (1 - c) / a0; }
      b2 = b0; a1 = -2 * c / a0; a2 = (1 - al) / a0;
    }
    float run(float x) { const float y = b0 * x + z1; z1 = b1 * x - a1 * y + z2; z2 = b2 * x - a2 * y; return y; }
    void reset() { z1 = z2 = 0; }
  };

  void clearBeats() { n_ = 0; pos_ = 0; rejects_ = 0; peakAvg_ = 0; lastBeat_ = 0; hrvN_ = 0; env_ = 0; }
  void push(uint32_t ibi) {
    ibis_[pos_] = (float)ibi; pos_ = (pos_ + 1) % 5; if (n_ < 5) ++n_;
    hrv_[hrvPos_] = (uint16_t)ibi; hrvPos_ = (hrvPos_ + 1) % HRV_N; if (hrvN_ < HRV_N) ++hrvN_;
    lastIbi_ = ibi;
  }
  float median() const {
    float s[5]; for (int i = 0; i < n_; ++i) s[i] = ibis_[i];
    for (int i = 1; i < n_; ++i) for (int j = i; j > 0 && s[j] < s[j - 1]; --j) { const float t = s[j]; s[j] = s[j - 1]; s[j - 1] = t; }
    return n_ ? s[n_ / 2] : 0;
  }
  float spread() const {                                            // SD / mean of the intervals
    if (n_ < 3) return 1;
    float m = 0, v = 0; for (int i = 0; i < n_; ++i) m += ibis_[i]; m /= n_;
    for (int i = 0; i < n_; ++i) v += (ibis_[i] - m) * (ibis_[i] - m);
    return sqrtf(v / n_) / m;
  }

  uint32_t minIbi_, maxIbi_; float minAmp_; uint32_t timeout_; float fs_;
  Biquad hp_, lp_;
  float dc_ = 0, start_ = 0, prev1_ = 0, prev2_ = 0, peakAvg_ = 0, env_ = 0;
  uint32_t lastBeat_ = 0, settleUntil_ = 0;
  float ibis_[5] = {0}; int n_ = 0, pos_ = 0, rejects_ = 0;
  static constexpr int HRV_N = 16;
  uint16_t hrv_[HRV_N] = {0};
  int hrvPos_ = 0, hrvN_ = 0;
  uint32_t lastIbi_ = 0;
};

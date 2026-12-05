// Narcolepsy screening engine, run once per second (once per simulated second in replay).
// A wrist-only, rule-based imitation of the clinical nap test (MSLT). It estimates:
//   - sleep stage from heart rate, stillness, skin conductance (wake / drowsy / light / deep / REM-like)
//   - sleep latency in a nap test (narcolepsy: <= 8 min)
//   - SOREMP: REM-like sleep within 15 min of sleep onset (narcolepsy hallmark)
//   - cataplexy-like events: sudden total stillness after activity, heart rate stays awake
//   - sleep attacks (sleep onset outside a nap test) and an early "sleep predicted" warning
// and combines them into a 0..100 risk score. Proof of concept for a university demo,
// not a medical device: thresholds are first guesses to be tuned on real recordings.
// Plain C++ (no Arduino calls) so it can be unit-tested on a PC.
#pragma once
#include <stdint.h>
#include <math.h>

namespace nb {

enum class Stage : uint8_t { Unknown = 0, Wake = 1, Drowsy = 2, Light = 3, Deep = 4, RemLike = 5 };
enum class TestState : uint8_t { None = 0, Waiting = 1, Scoring = 2, Finished = 3 };
enum RiskLevel : uint8_t { RISK_LOW = 0, RISK_MODERATE = 1, RISK_HIGH = 2 };

// Event bits returned by update() for the second in which they happened.
constexpr uint8_t EV_SLEEP_PREDICTED = 0x01;  // drowsy for a while: sleep onset expected soon
constexpr uint8_t EV_SOREMP          = 0x02;  // REM-like sleep within 15 min of onset (in a test)
constexpr uint8_t EV_CATAPLEXY       = 0x04;  // cataplexy-like event
constexpr uint8_t EV_TEST_DONE       = 0x08;  // nap test finished, results final
constexpr uint8_t EV_SLEEP_ONSET     = 0x10;  // sleep onset detected

constexpr uint16_t NONE16 = 0xFFFF;

struct ScreenInput {
  int hr;              // bpm, 0 = no reliable reading
  float rmssd;         // ms, 0 = not available
  int movement;        // 0..100
  bool movementValid;  // false while the motor runs or the IMU is missing
  float gsr;           // µS
  float tempC;
};

struct ScreenConfig {
  float drowsyRatio = 0.94f;   // window-mean HR / awake baseline at or below this, while still = drowsy
  float sleepRatio  = 0.90f;   // ... at or below this for onsetS seconds = asleep
  float deepRatio   = 0.86f;   // asleep, HR this low and steady = deep sleep
  float remMinRatio = 0.85f;   // REM-like: HR not as low as deep sleep
  float remHrSd     = 2.5f;    // REM-like: HR fluctuates (bpm, SD over 30 s)
  float remGsrSdMax = 0.08f;   // REM-like: skin conductance flat (µS, SD over 30 s)
  float steadyHrSd  = 2.0f;    // deep sleep: HR steady
  int stillMean = 3, stillMax = 12;   // 30-s window movement limits for "still"
  int wakeMove = 25;                  // one second at or above this wakes from sleep
  int wakeMean = 10;                  // or a 30-s window mean above this
  uint16_t onsetS = 60;               // still + low HR this long = sleep onset (two 30-s epochs)
  uint16_t remEpochS = 30;            // REM-like this long = one REM epoch
  uint16_t scoreAfterOnsetS = 900;    // MSLT: keep scoring 15 min after onset
  uint16_t soremWindowS = 900;        // SOREMP: REM within 15 min of onset
  uint16_t drowsyWarnS = 15;          // drowsy this long = "sleep predicted"
  uint16_t deepAfterS = 300;          // deep sleep only after this long asleep (N1 -> N2 -> N3)
  uint16_t cataMinS = 10;             // cataplexy-like: total stillness at least this long
  int cataActive = 20;                // ... right after movement at least this strong
  int cataStillMax = 3;               // ... and movement at or below this during it
  float cataHrRatio = 0.93f;          // ... while HR stays at or above this fraction of baseline
};

class NarcoScreen {
 public:
  explicit NarcoScreen(const ScreenConfig& c = ScreenConfig()) : c_(c) {}

  // ---- commands ----
  void startTest(uint16_t maxWaitS) {
    test_ = TestState::Waiting; testStart_ = t_; maxWait_ = maxWaitS;
    latency_ = NONE16; remLatency_ = NONE16; soremp_ = false; testOnset_ = 0; testEnd_ = 0;
    asleep_ = false; candRun_ = drowsyRun_ = remRun_ = 0; warned_ = false;
  }
  void stopTest() { if (test_ == TestState::Waiting || test_ == TestState::Scoring) { test_ = TestState::None; } }
  void resetSession() {
    naps_ = 0; latSum_ = 0; sorempCount_ = 0; cata_ = 0; attacks_ = 0;
    test_ = TestState::None; latency_ = remLatency_ = NONE16; soremp_ = false;
    base_ = 0; baseN_ = 0; asleep_ = false; candRun_ = drowsyRun_ = remRun_ = 0; warned_ = false; cataOn_ = false;
    for (int i = 0; i < W; ++i) { hrW_[i] = 0; mvW_[i] = 0; gsW_[i] = 0; }
    wPos_ = 0; wN_ = 0;
  }

  // ---- one second of data; returns EV_* bits ----
  uint8_t update(const ScreenInput& in) {
    ++t_;
    push(in);
    const Stats st = stats();
    uint8_t ev = 0;

    const bool hrOk = in.hr > 0 && st.hrN >= 10;
    if (base_ == 0 && in.hr > 0) base_ = (float)in.hr;
    const float ratio = (hrOk && base_ > 0) ? st.hrMean / base_ : 1.0f;
    const bool still = in.movementValid && st.mvMean <= c_.stillMean && st.mvMax <= c_.stillMax;

    if (!asleep_) {
      const bool drowsy = hrOk && still && ratio <= c_.drowsyRatio;
      const bool cand = hrOk && still && ratio <= c_.sleepRatio;
      drowsyRun_ = drowsy ? drowsyRun_ + 1 : 0;
      candRun_ = cand ? candRun_ + 1 : 0;
      stage_ = !hrOk ? Stage::Unknown : (drowsy ? Stage::Drowsy : Stage::Wake);
      // Awake baseline: only learned while clearly awake and moving, so it does not follow
      // the heart rate down as someone lies still and drifts off.
      if (hrOk && !still && in.movementValid) base_ += (baseN_ < 60 ? 0.05f : 0.01f) * ((float)in.hr - base_), ++baseN_;
      if (drowsyRun_ == c_.drowsyWarnS && !warned_) { warned_ = true; ev |= EV_SLEEP_PREDICTED; }
      cataplexy(in, ev);
      if (candRun_ >= c_.onsetS) {
        asleep_ = true; stage_ = Stage::Light; ev |= EV_SLEEP_ONSET; cataOn_ = false; sleepFor_ = c_.onsetS;
        onsetAt_ = t_ - c_.onsetS + 1; remRun_ = 0;
        if (test_ == TestState::Waiting) {
          test_ = TestState::Scoring; testOnset_ = onsetAt_;
          latency_ = (uint16_t)(onsetAt_ > testStart_ ? onsetAt_ - testStart_ : 0);
        } else if (test_ == TestState::None || test_ == TestState::Finished) {
          if (attacks_ < 255) ++attacks_;           // fell asleep outside a nap test
        }
      }
    } else {
      ++sleepFor_;
      if (in.movementValid && (in.movement >= c_.wakeMove || st.mvMean > c_.wakeMean)) {
        asleep_ = false; stage_ = Stage::Wake; candRun_ = drowsyRun_ = remRun_ = 0; warned_ = false;
      } else {
        const bool rem = still && hrOk && st.hrSd >= c_.remHrSd && st.gsSd <= c_.remGsrSdMax && ratio >= c_.remMinRatio;
        if (rem) stage_ = Stage::RemLike;
        else if (hrOk && sleepFor_ >= c_.deepAfterS && ratio <= c_.deepRatio && st.hrSd < c_.steadyHrSd) stage_ = Stage::Deep;
        else stage_ = Stage::Light;
        remRun_ = rem ? remRun_ + 1 : 0;
        if (remRun_ == c_.remEpochS && test_ == TestState::Scoring && remLatency_ == NONE16) {
          const uint32_t remStart = t_ - c_.remEpochS + 1;
          remLatency_ = (uint16_t)(remStart - testOnset_);
          if (remLatency_ <= c_.soremWindowS) { soremp_ = true; ev |= EV_SOREMP; }
        }
      }
    }

    // nap test timing (MSLT: end after maxWait with no sleep, or 15 min after onset)
    if (test_ == TestState::Waiting && t_ - testStart_ >= maxWait_) { latency_ = maxWait_; finish(ev); }
    else if (test_ == TestState::Scoring && t_ - testOnset_ >= c_.scoreAfterOnsetS) finish(ev);

    rmssd_ = in.rmssd;
    return ev;
  }

  // ---- results ----
  Stage stage() const { return stage_; }
  TestState testState() const { return test_; }
  bool asleep() const { return asleep_; }
  uint16_t elapsed() const {
    if (test_ == TestState::Waiting || test_ == TestState::Scoring) return (uint16_t)(t_ - testStart_);
    if (test_ == TestState::Finished) return (uint16_t)(testEnd_ - testStart_);
    return 0;
  }
  uint16_t sleepLatency() const { return latency_; }
  uint16_t remLatency() const { return remLatency_; }
  bool sorempThisTest() const { return soremp_; }
  uint8_t sorempCount() const { return sorempCount_; }
  uint8_t napsDone() const { return naps_; }
  uint8_t cataplexyCount() const { return cata_; }
  uint8_t sleepAttacks() const { return attacks_; }
  float baseline() const { return base_; }
  float rmssd() const { return rmssd_; }

  // Risk 0..100 from finished naps plus the nap in progress (once it has a sleep onset).
  uint8_t risk() const {
    uint32_t n = naps_, lat = latSum_; uint32_t sr = sorempCount_;
    if (test_ == TestState::Scoring) { ++n; lat += latency_; if (soremp_) ++sr; }
    int s = 0;
    if (n) {
      const float m = (float)lat / n;               // mean sleep latency, seconds
      s += m <= 300 ? 40 : m <= 480 ? 30 : m <= 600 ? 15 : 0;
    }
    s += 25 * (int)(sr > 2 ? 2 : sr);                // SOREMPs (clinic wants 2 or more)
    s += 10 * (cata_ > 2 ? 2 : cata_);
    s += 5 * (attacks_ > 2 ? 2 : attacks_);
    return (uint8_t)(s > 100 ? 100 : s);
  }
  RiskLevel riskLevel() const { const uint8_t r = risk(); return r >= 60 ? RISK_HIGH : r >= 30 ? RISK_MODERATE : RISK_LOW; }

 private:
  static constexpr int W = 30;   // 30-s rolling window (one sleep-scoring epoch)
  struct Stats { int hrN; float hrMean, hrSd, mvMean; int mvMax; float gsSd; };

  void push(const ScreenInput& in) {
    hrW_[wPos_] = (int16_t)in.hr; mvW_[wPos_] = (int16_t)(in.movementValid ? in.movement : -1); gsW_[wPos_] = in.gsr;
    wPos_ = (wPos_ + 1) % W; if (wN_ < W) ++wN_;
  }
  int mvAgo(int age) const { return age < wN_ ? mvW_[(wPos_ - 1 - age + 2 * W) % W] : -1; }  // age 0 = now

  Stats stats() const {
    Stats s{0, 0, 0, 0, 0, 0};
    float hs = 0, hs2 = 0, gs = 0, gs2 = 0, ms = 0; int mn = 0;
    for (int i = 0; i < wN_; ++i) {
      const int h = hrW_[i];
      if (h > 0) { hs += h; hs2 += (float)h * h; ++s.hrN; }
      if (mvW_[i] >= 0) { ms += mvW_[i]; ++mn; if (mvW_[i] > s.mvMax) s.mvMax = mvW_[i]; }
      gs += gsW_[i]; gs2 += gsW_[i] * gsW_[i];
    }
    if (s.hrN) { s.hrMean = hs / s.hrN; s.hrSd = sqrtf(fmaxf(0, hs2 / s.hrN - s.hrMean * s.hrMean)); }
    s.mvMean = mn ? ms / mn : 0;
    if (wN_) { const float gm = gs / wN_; s.gsSd = sqrtf(fmaxf(0, gs2 / wN_ - gm * gm)); }
    return s;
  }

  void cataplexy(const ScreenInput& in, uint8_t& ev) {
    if (!in.movementValid) { cataOn_ = false; return; }
    const bool hrAwake = in.hr > 0 && base_ > 0 && in.hr >= c_.cataHrRatio * base_;
    if (!cataOn_) {
      int recent = 0;                                   // strongest movement 3..10 s ago
      for (int a = 3; a <= 10; ++a) { const int m = mvAgo(a); if (m > recent) recent = m; }
      if (in.movement <= c_.cataStillMax && recent >= c_.cataActive && hrAwake) { cataOn_ = true; cataLen_ = 1; cataDone_ = false; }
    } else {
      if (in.movement > c_.cataStillMax || !hrAwake) { cataOn_ = false; return; }   // moved again, or HR fell (dozing)
      if (++cataLen_ >= c_.cataMinS && !cataDone_) { cataDone_ = true; if (cata_ < 255) ++cata_; ev |= EV_CATAPLEXY; }
    }
  }

  void finish(uint8_t& ev) {
    test_ = TestState::Finished; testEnd_ = t_;
    if (naps_ < 255) ++naps_;
    latSum_ += latency_ == NONE16 ? maxWait_ : latency_;
    if (soremp_ && sorempCount_ < 255) ++sorempCount_;
    ev |= EV_TEST_DONE;
  }

  ScreenConfig c_;
  uint32_t t_ = 0;
  int16_t hrW_[W] = {0}, mvW_[W] = {0}; float gsW_[W] = {0};
  int wPos_ = 0, wN_ = 0;
  float base_ = 0, rmssd_ = 0; uint32_t baseN_ = 0;
  Stage stage_ = Stage::Unknown;
  bool asleep_ = false, warned_ = false;
  uint32_t candRun_ = 0, drowsyRun_ = 0, remRun_ = 0, onsetAt_ = 0, sleepFor_ = 0;
  bool cataOn_ = false, cataDone_ = false; uint32_t cataLen_ = 0;
  TestState test_ = TestState::None;
  uint32_t testStart_ = 0, testOnset_ = 0, testEnd_ = 0; uint16_t maxWait_ = 1200;
  uint16_t latency_ = NONE16, remLatency_ = NONE16; bool soremp_ = false;
  uint8_t naps_ = 0, sorempCount_ = 0, cata_ = 0, attacks_ = 0; uint32_t latSum_ = 0;
};

inline const char* stageName(Stage s) {
  switch (s) { case Stage::Wake: return "wake"; case Stage::Drowsy: return "drowsy"; case Stage::Light: return "light";
               case Stage::Deep: return "deep"; case Stage::RemLike: return "REM-like"; default: return "unknown"; }
}

}  // namespace nb

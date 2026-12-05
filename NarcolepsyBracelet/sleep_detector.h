// On-device sleep detector, run once per second.
// Asleep when HR is >= dropFraction below the rolling awake baseline AND movement stays
// <= stillMax for stillSeconds. Cleared by clear wake movement or acknowledge() (0x10).
// Plain C++ (no Arduino calls) so it can be unit-tested on a PC.
#pragma once
#include <stdint.h>

template <uint32_t WINDOW_S>
class SleepDetector {
 public:
  enum class Event { None, FellAsleep, Woke };

  SleepDetector(float dropFraction, int stillMax, uint32_t stillSeconds, int wakeMovement,
                uint32_t baselineMinS, uint32_t ackGraceS)
      : drop_(dropFraction), stillMax_(stillMax), stillSeconds_(stillSeconds),
        wakeMovement_(wakeMovement), baselineMin_(baselineMinS), grace_(ackGraceS) {}

  // hr: bpm or 0 (invalid). movement: 0..100. movementValid: false while the motor is
  // running (its vibration would read as movement) or the IMU is missing.
  Event update(int hr, int movement, bool movementValid) {
    if (graceLeft_) --graceLeft_;

    if (asleep_) {
      if (movementValid && movement >= wakeMovement_) {
        asleep_ = false; still_ = 0;
        return Event::Woke;
      }
      return Event::None;
    }

    const float base = baseline();
    const bool hrLow = hr > 0 && base > 0 && hr <= base * (1.0f - drop_);
    const bool isStill = movementValid && movement <= stillMax_;
    still_ = (hrLow && isStill && graceLeft_ == 0) ? still_ + 1 : 0;

    // Feed the awake baseline, but not with the low readings we are trying to detect.
    push((hr > 0 && !hrLow) ? (uint8_t)(hr > 255 ? 255 : hr) : 0);

    if (still_ >= stillSeconds_) {
      asleep_ = true; still_ = 0;
      return Event::FellAsleep;
    }
    return Event::None;
  }

  // "I'm awake" from the app: clear the flag and restart the countdown (baseline is kept).
  void acknowledge() { asleep_ = false; still_ = 0; graceLeft_ = grace_; }

  bool asleep() const { return asleep_; }
  float baseline() const { return n_ >= baselineMin_ ? (float)sum_ / n_ : 0.0f; }
  uint32_t stillSeconds() const { return still_; }

 private:
  void push(uint8_t v) {  // 1 slot per second, 0 = no valid awake reading
    const uint8_t old = ring_[pos_];
    if (old) { sum_ -= old; --n_; }
    ring_[pos_] = v;
    if (v) { sum_ += v; ++n_; }
    pos_ = (pos_ + 1) % WINDOW_S;
  }

  float drop_; int stillMax_; uint32_t stillSeconds_; int wakeMovement_;
  uint32_t baselineMin_, grace_;
  bool asleep_ = false;
  uint32_t still_ = 0, graceLeft_ = 0;
  uint8_t ring_[WINDOW_S] = {0};
  uint32_t pos_ = 0, sum_ = 0, n_ = 0;
};

#pragma once
#include <cstdint>

namespace lite_sensor {
// The control task owns this state. Initialization alone never authorizes output.
class Recovery {
 public:
  bool active() const { return phase_ != Phase::Playing; }
  uint32_t attempts() const { return attempts_; }

  void failed(uint32_t now) {
    phase_ = Phase::Waiting;
    since_ = now;
  }
  bool retryDue(uint32_t now) const {
    return phase_ == Phase::Waiting && now - since_ >= 2000;
  }
  void attempting() { ++attempts_; }
  void initialized(uint32_t now) {
    phase_ = Phase::FirstFrame;
    since_ = now;
  }
  void restartWatch(uint32_t now) {
    if (phase_ != Phase::Waiting) since_ = now;
    if (phase_ == Phase::SecondFrame) phase_ = Phase::FirstFrame;
  }
  bool stale(uint32_t now, uint32_t limit) const {
    return phase_ != Phase::Waiting && now - since_ > limit;
  }
  bool frame(uint32_t now, uint32_t limit) {
    if (phase_ == Phase::Waiting) return false;
    if (active() && (phase_ == Phase::FirstFrame || stale(now, limit))) {
      phase_ = Phase::SecondFrame;
      since_ = now;
      return false;
    }
    phase_ = Phase::Playing;
    since_ = now;
    return true;
  }

 private:
  enum class Phase { Playing, Waiting, FirstFrame, SecondFrame };
  Phase phase_ = Phase::Playing;
  uint32_t since_ = 0;
  uint32_t attempts_ = 0;
};
} // namespace lite_sensor

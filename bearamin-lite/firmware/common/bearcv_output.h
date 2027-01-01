#pragma once

#include <algorithm>
#include <cmath>
#include <cstdint>

#include "trajectory_keyframe.h"

namespace bearcv {

constexpr uint16_t kDacMaximum = 4095;
constexpr uint16_t kBipolarZeroCode = 2048;
constexpr uint16_t kBipolarBiasCode = 3472;

inline float normalizedKnob(uint16_t sample, uint16_t maximum = 4095) {
  if (maximum == 0) return 0.0f;
  float value = static_cast<float>(std::min(sample, maximum)) / maximum;
  if (value < 0.01f) return 0.0f;
  if (value > 0.99f) return 1.0f;
  return value;
}

inline uint16_t unipolarDacCode(uint16_t norm12, float range) {
  const float value = std::min<uint16_t>(norm12, kDacMaximum) *
                      std::max(0.0f, std::min(1.0f, range));
  return static_cast<uint16_t>(std::round(value));
}

inline uint16_t bipolarDacCode(uint16_t norm12, float range) {
  const float amount = std::max(0.0f, std::min(1.0f, range));
  const int32_t signedCode = static_cast<int32_t>(
      std::min<uint16_t>(norm12, kDacMaximum)) - kBipolarZeroCode;
  const int32_t result = kBipolarZeroCode +
      static_cast<int32_t>(std::round(signedCode * amount));
  return static_cast<uint16_t>(std::max<int32_t>(0, std::min<int32_t>(kDacMaximum, result)));
}

inline uint8_t trajectorySlewStep(float knob) {
  const float unit = std::max(0.0f, std::min(1.0f, knob));
  // Preserve the physical-knob direction: counter-clockwise is fast, while
  // the portable step contract uses 0 = slow and 32 = fast.
  const uint8_t fastnessStep = static_cast<uint8_t>(std::round(unit * 32.0f));
  return static_cast<uint8_t>(32u - fastnessStep);
}

inline uint16_t trajectoryTauMs(float knob) {
  return bearamin_trajectory::tauForSlewStep(trajectorySlewStep(knob));
}

struct SixCvCodes {
  uint16_t xUnipolar;
  uint16_t yUnipolar;
  uint16_t zUnipolar;
  uint16_t xBipolar;
  uint16_t yBipolar;
  uint16_t zBipolar;
};

inline SixCvCodes safeZeroCodes() {
  return {0, 0, 0, kBipolarZeroCode, kBipolarZeroCode, kBipolarZeroCode};
}

inline SixCvCodes targetCodes(bool present,
                              uint16_t xNorm,
                              uint16_t yNorm,
                              uint16_t zNorm,
                              float range) {
  if (!present) return safeZeroCodes();
  return {
      unipolarDacCode(xNorm, range),
      unipolarDacCode(yNorm, range),
      unipolarDacCode(zNorm, range),
      bipolarDacCode(xNorm, range),
      bipolarDacCode(yNorm, range),
      bipolarDacCode(zNorm, range),
  };
}

// Keep fractional codes between services so slow slews reach their endpoints.
class CvSlew {
 public:
  void reset() {
    values_[0] = values_[1] = values_[2] = 0;
    values_[3] = values_[4] = values_[5] = kBipolarZeroCode;
    previousUs_ = 0;
  }

  SixCvCodes step(const SixCvCodes& target, uint64_t nowUs, uint16_t tauMs) {
    const float alpha = previousUs_ && tauMs
        ? -std::expm1(-float(nowUs - previousUs_) / (1000.f * tauMs)) : 1.f;
    previousUs_ = nowUs;
    const uint16_t codes[] = {target.xUnipolar, target.yUnipolar, target.zUnipolar,
                              target.xBipolar, target.yBipolar, target.zBipolar};
    uint16_t result[6];
    for (unsigned i = 0; i < 6; ++i) {
      values_[i] += alpha * (codes[i] - values_[i]);
      result[i] = uint16_t(std::lround(values_[i]));
    }
    return {result[0], result[1], result[2], result[3], result[4], result[5]};
  }

 private:
  float values_[6] = {};
  uint64_t previousUs_ = 0;
};

} // namespace bearcv

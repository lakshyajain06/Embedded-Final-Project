#pragma once

#include "MotionDetector.h"

class DropDetector {
 public:
  void reset() {
    lowSamples = 0;
    awaitingImpact = false;
  }

  bool add(const int16_t (&accel)[3], uint32_t nowMs) {
    // Compare the three-axis magnitude so board orientation does not matter.
    float magnitudeSquared = 0;
    for (int16_t raw : accel) {
      const float axisG = raw * accelGPerCount;
      magnitudeSquared += axisG * axisG;
    }

    if (magnitudeSquared < lowAccelerationG * lowAccelerationG) {
      if (lowSamples < requiredLowSamples) ++lowSamples;
      return false;
    }

    if (lowSamples == requiredLowSamples) {
      lowEndedMs = nowMs;
      awaitingImpact = true;
    }
    lowSamples = 0;

    if (!awaitingImpact) return false;
    if (nowMs - lowEndedMs > impactWindowMs) {
      awaitingImpact = false;
      return false;
    }
    if (magnitudeSquared < impactG * impactG) return false;
    awaitingImpact = false;
    return true;
  }

 private:
  static constexpr float lowAccelerationG = 0.65f;
  static constexpr float impactG = 3.0f;
  static constexpr unsigned requiredLowSamples = 2;
  static constexpr uint32_t impactWindowMs = 500;
  unsigned lowSamples = 0;
  uint32_t lowEndedMs = 0;
  bool awaitingImpact = false;
};

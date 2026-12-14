#pragma once

#include <math.h>
#include <stddef.h>
#include <stdint.h>

constexpr size_t sampleRateHz = 50;
constexpr size_t windowSamples = 3 * sampleRateHz;
constexpr size_t motionWindowSamples = 3 * sampleRateHz / 2;
constexpr size_t motionStepSamples = sampleRateHz / 5;
constexpr float triggerAccelRms = 0.90f;
constexpr float triggerGyroRms = 150.0f;
constexpr float triggerJerkRms = 50.0f;
constexpr float triggerCorrelation = 0.50f;
constexpr float accelGPerCount = 0.000488f;
constexpr float gyroDpsPerCount = 0.070f;

struct MotionSample {
  int16_t accel[3];
  int16_t gyro[3];
};

struct MotionFeatures {
  float accelRms = 0;
  float gyroRms = 0;
  float jerkRms = 0;
  float correlation = 0;
};

class MotionDetector {
 public:
  void resetWindow() {
    next = 0;
    historyCount = 0;
    startAnalysis();
  }

  void startAnalysis() {
    analysisCount = 0;
    sinceAnalysis = 0;
    candidateWindows = 0;
  }

  bool add(const MotionSample& sample, bool analyze = true) {
    samples[next] = sample;
    next = (next + 1) % windowSamples;
    if (historyCount < windowSamples) ++historyCount;
    if (!analyze) return false;
    if (analysisCount < motionWindowSamples) {
      ++analysisCount;
      if (analysisCount < motionWindowSamples) return false;
    } else if (++sinceAnalysis < motionStepSamples) {
      return false;
    }
    sinceAnalysis = 0;

    measureEnergy(latest.accelRms, latest.gyroRms);
    latest.jerkRms = measureJerk();
    const bool motionCandidate = latest.accelRms >= triggerAccelRms &&
                                 latest.gyroRms >= triggerGyroRms &&
                                 latest.jerkRms >= triggerJerkRms;
    latest.correlation = 0;
    if (motionCandidate) {
      latest.correlation = fmaxf(measureRhythm(Sensor::accelerometer, accelMean),
                                measureRhythm(Sensor::gyroscope, gyroMean));
    }
    // Demonstration thresholds for sustained vigorous, rhythmic wrist motion.
    const bool candidate = motionCandidate && latest.correlation >= triggerCorrelation;
    candidateWindows = candidate ? candidateWindows + 1 : 0;
    if (candidateWindows < 2) return false;
    candidateWindows = 0;
    return true;
  }

  const MotionSample& at(size_t i) const {
    return samples[(next + windowSamples - historyCount + i) % windowSamples];
  }
  size_t sampleCount() const { return historyCount; }
  const MotionFeatures& features() const { return latest; }

 private:
  enum class Sensor { accelerometer, gyroscope };

  MotionSample samples[windowSamples]{};
  MotionFeatures latest;
  float accelMean[3]{};
  float gyroMean[3]{};
  size_t next = 0;
  size_t historyCount = 0;
  size_t analysisCount = 0;
  size_t sinceAnalysis = 0;
  unsigned candidateWindows = 0;

  const MotionSample& motionSample(size_t i) const {
    return samples[(next + windowSamples - motionWindowSamples + i) % windowSamples];
  }

  void measureEnergy(float& accelRms, float& gyroRms) {
    float accelVariance = 0, gyroVariance = 0;
    for (size_t axis = 0; axis < 3; ++axis) {
      float accelSum = 0, accelSquares = 0, gyroSum = 0, gyroSquares = 0;
      for (size_t i = 0; i < motionWindowSamples; ++i) {
        const MotionSample& sample = motionSample(i);
        const float a = sample.accel[axis];
        const float g = sample.gyro[axis];
        accelSum += a;
        accelSquares += a * a;
        gyroSum += g;
        gyroSquares += g * g;
      }
      accelMean[axis] = accelSum / motionWindowSamples;
      gyroMean[axis] = gyroSum / motionWindowSamples;
      accelVariance += accelSquares / motionWindowSamples - accelMean[axis] * accelMean[axis];
      gyroVariance += gyroSquares / motionWindowSamples - gyroMean[axis] * gyroMean[axis];
    }
    accelRms = sqrtf(fmaxf(0, accelVariance)) * accelGPerCount;
    gyroRms = sqrtf(fmaxf(0, gyroVariance)) * gyroDpsPerCount;
  }

  float measureJerk() const {
    float squaredChanges = 0;
    const MotionSample* previous = &motionSample(0);
    for (size_t i = 1; i < motionWindowSamples; ++i) {
      const MotionSample& current = motionSample(i);
      for (size_t axis = 0; axis < 3; ++axis) {
        const float change = static_cast<float>(current.accel[axis]) - previous->accel[axis];
        squaredChanges += change * change;
      }
      previous = &current;
    }
    // Convert the RMS difference between adjacent 50 Hz samples to g/s.
    return sqrtf(squaredChanges / (motionWindowSamples - 1)) * accelGPerCount * sampleRateHz;
  }

  float measureRhythm(Sensor sensor, const float* mean) const {
    // Look for a reversal and a repeat at a lag of 160–500 ms at 50 Hz.
    constexpr size_t maxRepeatLagSamples = sampleRateHz / 2;
    bool reversed = false;
    float best = 0;
    for (size_t lag = 4; lag <= maxRepeatLagSamples; ++lag) {
      float dot = 0, firstPower = 0, secondPower = 0;
      for (size_t i = lag; i < motionWindowSamples; ++i) {
        const MotionSample& first = motionSample(i - lag);
        const MotionSample& second = motionSample(i);
        const int16_t* firstAxes = sensor == Sensor::accelerometer ? first.accel : first.gyro;
        const int16_t* secondAxes = sensor == Sensor::accelerometer ? second.accel : second.gyro;
        for (size_t axis = 0; axis < 3; ++axis) {
          const float a = firstAxes[axis] - mean[axis];
          const float b = secondAxes[axis] - mean[axis];
          dot += a * b;
          firstPower += a * a;
          secondPower += b * b;
        }
      }
      const float scale = sqrtf(firstPower * secondPower);
      if (dot < -0.1f * scale) reversed = true;
      if (reversed && lag >= 8 && scale > 0) best = fmaxf(best, dot / scale);
    }
    return best;
  }
};

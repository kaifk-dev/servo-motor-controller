#include "controller_logic.h"

namespace {

uint8_t clampAngle180(uint8_t value) {
  return value > 180 ? 180 : value;
}

}  // namespace

ControllerConfig defaultControllerConfig() {
  ControllerConfig cfg;
  cfg.minAngle = 10;
  cfg.maxAngle = 170;
  cfg.smoothingStepDeg = 2;
  cfg.sweepStepDeg = 2;
  cfg.sampleIntervalMs = 20;
  cfg.sweepIntervalMs = 25;
  cfg.debounceDelayMs = 50;
  cfg.serialLogIntervalMs = 500;
  return cfg;
}

void sanitizeAngleBounds(uint8_t rawMin, uint8_t rawMax, uint8_t& outMin, uint8_t& outMax) {
  uint8_t minClamped = clampAngle180(rawMin);
  uint8_t maxClamped = clampAngle180(rawMax);
  if (minClamped > maxClamped) {
    uint8_t temp = minClamped;
    minClamped = maxClamped;
    maxClamped = temp;
  }
  outMin = minClamped;
  outMax = maxClamped;
}

uint8_t mapPotentiometerToAngle(int16_t rawAdc, uint8_t minAngle, uint8_t maxAngle) {
  uint8_t safeMin = 0;
  uint8_t safeMax = 180;
  sanitizeAngleBounds(minAngle, maxAngle, safeMin, safeMax);

  int32_t clampedAdc = rawAdc;
  if (clampedAdc < 0) {
    clampedAdc = 0;
  } else if (clampedAdc > 1023) {
    clampedAdc = 1023;
  }

  const int32_t span = static_cast<int32_t>(safeMax) - static_cast<int32_t>(safeMin);
  // Rounded integer scaling across 0..1023 -> [safeMin, safeMax]
  const int32_t mapped = safeMin + ((clampedAdc * span + 511) / 1023);
  return static_cast<uint8_t>(mapped);
}

uint8_t smoothServoAngle(uint8_t currentAngle, uint8_t targetAngle, uint8_t stepDeg,
                         uint8_t minAngle, uint8_t maxAngle) {
  uint8_t safeMin = 0;
  uint8_t safeMax = 180;
  sanitizeAngleBounds(minAngle, maxAngle, safeMin, safeMax);

  uint8_t clampedCurrent = currentAngle;
  if (clampedCurrent < safeMin) clampedCurrent = safeMin;
  if (clampedCurrent > safeMax) clampedCurrent = safeMax;

  uint8_t clampedTarget = targetAngle;
  if (clampedTarget < safeMin) clampedTarget = safeMin;
  if (clampedTarget > safeMax) clampedTarget = safeMax;

  if (stepDeg == 0 || clampedCurrent == clampedTarget) {
    return clampedTarget;
  }

  if (clampedCurrent < clampedTarget) {
    uint16_t next = static_cast<uint16_t>(clampedCurrent) + stepDeg;
    return next >= clampedTarget ? clampedTarget : static_cast<uint8_t>(next);
  }

  if (clampedCurrent <= clampedTarget + stepDeg) {
    return clampedTarget;
  }
  return static_cast<uint8_t>(clampedCurrent - stepDeg);
}

DebounceButton::DebounceButton(uint32_t debounceDelayMs)
    : debounceDelayMs_(debounceDelayMs),
      lastRawState_(false),
      stableState_(false),
      lastDebounceTimeMs_(0),
      initialized_(false) {}

bool DebounceButton::update(bool rawPressed, uint32_t nowMs) {
  if (!initialized_) {
    initialized_ = true;
    lastRawState_ = rawPressed;
    stableState_ = rawPressed;
    lastDebounceTimeMs_ = nowMs;
    return false;
  }

  if (rawPressed != lastRawState_) {
    lastDebounceTimeMs_ = nowMs;
    lastRawState_ = rawPressed;
  }

  bool pressedEvent = false;
  if (static_cast<uint32_t>(nowMs - lastDebounceTimeMs_) >= debounceDelayMs_) {
    if (rawPressed != stableState_) {
      stableState_ = rawPressed;
      if (stableState_) {
        pressedEvent = true;
      }
    }
  }
  return pressedEvent;
}

ServoController::ServoController(const ControllerConfig& config)
    : config_(config),
      minAngle_(0),
      maxAngle_(180),
      mode_(MODE_MANUAL),
      currentAngle_(90),
      targetAngle_(90),
      sweepDirection_(1),
      lastSampleMs_(0),
      lastSweepMs_(0),
      lastSerialLogMs_(0),
      timingInitialized_(false),
      button_(config.debounceDelayMs) {
  sanitizeAngleBounds(config_.minAngle, config_.maxAngle, minAngle_, maxAngle_);
  const uint8_t midpoint = static_cast<uint8_t>((static_cast<uint16_t>(minAngle_) + maxAngle_) / 2);
  currentAngle_ = midpoint;
  targetAngle_ = midpoint;
}

TickResult ServoController::tick(uint32_t nowMs, int16_t rawAdc, bool rawButtonPressed) {
  if (!timingInitialized_) {
    timingInitialized_ = true;
    lastSampleMs_ = nowMs;
    lastSweepMs_ = nowMs;
    lastSerialLogMs_ = nowMs;
  }

  TickResult result;
  result.modeChanged = false;
  result.angleChanged = false;
  result.shouldLogSerial = false;

  if (button_.update(rawButtonPressed, nowMs)) {
    mode_ = (mode_ == MODE_MANUAL) ? MODE_SWEEP : MODE_MANUAL;
    result.modeChanged = true;
    result.shouldLogSerial = true;
    if (mode_ == MODE_SWEEP) {
      targetAngle_ = currentAngle_;
      sweepDirection_ = (currentAngle_ >= maxAngle_) ? -1 : 1;
      lastSweepMs_ = nowMs;
    } else {
      lastSampleMs_ = nowMs;
    }
  }

  const uint8_t previousAngle = currentAngle_;

  if (mode_ == MODE_MANUAL) {
    if (static_cast<uint32_t>(nowMs - lastSampleMs_) >= config_.sampleIntervalMs) {
      lastSampleMs_ = nowMs;
      targetAngle_ = mapPotentiometerToAngle(rawAdc, minAngle_, maxAngle_);
      currentAngle_ = smoothServoAngle(
          currentAngle_, targetAngle_, config_.smoothingStepDeg, minAngle_, maxAngle_);
    }
  } else {
    if (static_cast<uint32_t>(nowMs - lastSweepMs_) >= config_.sweepIntervalMs) {
      lastSweepMs_ = nowMs;
      int16_t next = static_cast<int16_t>(currentAngle_) +
                     (static_cast<int16_t>(sweepDirection_) * config_.sweepStepDeg);

      if (next >= static_cast<int16_t>(maxAngle_)) {
        currentAngle_ = maxAngle_;
        sweepDirection_ = -1;
      } else if (next <= static_cast<int16_t>(minAngle_)) {
        currentAngle_ = minAngle_;
        sweepDirection_ = 1;
      } else {
        currentAngle_ = static_cast<uint8_t>(next);
      }
      targetAngle_ = currentAngle_;
    }
  }

  result.angleChanged = (currentAngle_ != previousAngle);
  result.currentAngle = currentAngle_;
  result.targetAngle = targetAngle_;
  result.mode = mode_;

  if (static_cast<uint32_t>(nowMs - lastSerialLogMs_) >= config_.serialLogIntervalMs) {
    lastSerialLogMs_ = nowMs;
    result.shouldLogSerial = true;
  }

  return result;
}

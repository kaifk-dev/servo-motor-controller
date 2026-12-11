#ifndef CONTROLLER_LOGIC_H
#define CONTROLLER_LOGIC_H

#include <stdint.h>

enum OperatingMode : uint8_t {
  MODE_MANUAL = 0,
  MODE_SWEEP = 1
};

struct ControllerConfig {
  uint8_t minAngle;
  uint8_t maxAngle;
  uint8_t smoothingStepDeg;
  uint8_t sweepStepDeg;
  uint32_t sampleIntervalMs;
  uint32_t sweepIntervalMs;
  uint32_t debounceDelayMs;
  uint32_t serialLogIntervalMs;
};

struct TickResult {
  uint8_t targetAngle;
  uint8_t currentAngle;
  OperatingMode mode;
  bool angleChanged;
  bool modeChanged;
  bool shouldLogSerial;
};

/// Return a safe default configuration for SG90 servo control on Arduino Uno.
ControllerConfig defaultControllerConfig();

/// Clamp an angle to [0, 180] and ensure min <= max.
void sanitizeAngleBounds(uint8_t rawMin, uint8_t rawMax, uint8_t& outMin, uint8_t& outMax);

/// Map a 10-bit ADC value (0..1023) to [minAngle, maxAngle] with rounding and clamping.
uint8_t mapPotentiometerToAngle(int16_t rawAdc, uint8_t minAngle, uint8_t maxAngle);

/// Move currentAngle toward targetAngle by at most stepDeg without overshooting.
uint8_t smoothServoAngle(uint8_t currentAngle, uint8_t targetAngle, uint8_t stepDeg,
                         uint8_t minAngle, uint8_t maxAngle);

/// Non-blocking button debouncer safe against millis() wraparound.
class DebounceButton {
 public:
  explicit DebounceButton(uint32_t debounceDelayMs = 50);

  /// Update debouncer state; returns true once per stable rising-edge press.
  bool update(bool rawPressed, uint32_t nowMs);

  bool isPressed() const { return stableState_; }

 private:
  uint32_t debounceDelayMs_;
  bool lastRawState_;
  bool stableState_;
  uint32_t lastDebounceTimeMs_;
  bool initialized_;
};

/// Pure state machine driving Manual Potentiometer and Auto Sweep modes.
class ServoController {
 public:
  explicit ServoController(const ControllerConfig& config);

  /// Advance controller state using non-blocking millis() timing.
  TickResult tick(uint32_t nowMs, int16_t rawAdc, bool rawButtonPressed);

  OperatingMode mode() const { return mode_; }
  uint8_t currentAngle() const { return currentAngle_; }
  uint8_t targetAngle() const { return targetAngle_; }
  uint8_t minAngle() const { return minAngle_; }
  uint8_t maxAngle() const { return maxAngle_; }

 private:
  ControllerConfig config_;
  uint8_t minAngle_;
  uint8_t maxAngle_;
  OperatingMode mode_;
  uint8_t currentAngle_;
  uint8_t targetAngle_;
  int8_t sweepDirection_;
  uint32_t lastSampleMs_;
  uint32_t lastSweepMs_;
  uint32_t lastSerialLogMs_;
  bool timingInitialized_;
  DebounceButton button_;
};

#endif  // CONTROLLER_LOGIC_H

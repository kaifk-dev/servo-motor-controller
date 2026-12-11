#include <cassert>
#include <cstdint>
#include <iostream>

#include "../firmware/servo_motor_controller/controller_logic.h"

namespace {

void testAngleMappingAndClamping() {
  assert(mapPotentiometerToAngle(0, 0, 180) == 0);
  assert(mapPotentiometerToAngle(1023, 0, 180) == 180);
  assert(mapPotentiometerToAngle(512, 0, 180) == 90);

  // Custom safe mechanical bounds (10..170)
  assert(mapPotentiometerToAngle(0, 10, 170) == 10);
  assert(mapPotentiometerToAngle(1023, 10, 170) == 170);

  // Out-of-range ADC clamping
  assert(mapPotentiometerToAngle(-50, 10, 170) == 10);
  assert(mapPotentiometerToAngle(2048, 10, 170) == 170);

  // Swapped or >180 bounds are sanitized safely
  uint8_t outMin = 0;
  uint8_t outMax = 0;
  sanitizeAngleBounds(220, 20, outMin, outMax);
  assert(outMin == 20 && outMax == 180);
}

void testSmoothingStepLimits() {
  // Stepping upward without overshoot
  assert(smoothServoAngle(20, 25, 2, 10, 170) == 22);
  assert(smoothServoAngle(24, 25, 2, 10, 170) == 25);

  // Stepping downward without undershoot
  assert(smoothServoAngle(50, 40, 3, 10, 170) == 47);
  assert(smoothServoAngle(42, 40, 3, 10, 170) == 40);

  // Target clamped inside configured limits
  assert(smoothServoAngle(169, 180, 5, 10, 170) == 170);
  assert(smoothServoAngle(12, 0, 5, 10, 170) == 10);
}

void testButtonDebouncingAndRollover() {
  DebounceButton btn(50);

  // Initial state: unpressed
  assert(btn.update(false, 0) == false);

  // Short bounce glitch (<50 ms) must not trigger a press
  assert(btn.update(true, 10) == false);
  assert(btn.update(false, 25) == false);
  assert(btn.update(true, 30) == false);
  assert(btn.update(false, 45) == false);
  assert(btn.isPressed() == false);

  // Stable press lasting >= 50 ms fires exactly once
  assert(btn.update(true, 100) == false);
  assert(btn.update(true, 149) == false);
  assert(btn.update(true, 150) == true);
  assert(btn.update(true, 200) == false);

  // Release and re-press across uint32_t millis() wraparound
  assert(btn.update(false, 0xFFFFFFE0u) == false);
  assert(btn.update(false, 0x00000030u) == false);
  assert(btn.update(true, 0x00000040u) == false);
  assert(btn.update(true, 0x00000072u) == true);
}

void testControllerModeTransitionsAndSweep() {
  ControllerConfig cfg = defaultControllerConfig();
  cfg.minAngle = 20;
  cfg.maxAngle = 30;
  cfg.smoothingStepDeg = 5;
  cfg.sweepStepDeg = 5;
  cfg.sampleIntervalMs = 20;
  cfg.sweepIntervalMs = 25;
  cfg.debounceDelayMs = 50;
  cfg.serialLogIntervalMs = 500;

  ServoController ctrl(cfg);
  assert(ctrl.mode() == MODE_MANUAL);
  assert(ctrl.currentAngle() == 25);  // Midpoint of 20..30

  // Manual move toward 1023 (maxAngle = 30)
  TickResult r1 = ctrl.tick(0, 1023, false);
  assert(r1.mode == MODE_MANUAL);

  TickResult r2 = ctrl.tick(20, 1023, false);
  assert(r2.currentAngle == 30);
  assert(r2.angleChanged == true);

  // Debounced button press toggles to MODE_SWEEP
  ctrl.tick(30, 1023, true);
  TickResult modeSwitch = ctrl.tick(80, 1023, true);
  assert(modeSwitch.modeChanged == true);
  assert(modeSwitch.mode == MODE_SWEEP);

  // Sweep moves from 30 down toward 20 when starting at maxAngle
  TickResult s1 = ctrl.tick(105, 1023, false);
  assert(s1.currentAngle == 25);
  TickResult s2 = ctrl.tick(130, 1023, false);
  assert(s2.currentAngle == 20);
  TickResult s3 = ctrl.tick(155, 1023, false);
  assert(s3.currentAngle == 25);  // Reversed back upward
}

}  // namespace

int main() {
  testAngleMappingAndClamping();
  testSmoothingStepLimits();
  testButtonDebouncingAndRollover();
  testControllerModeTransitionsAndSweep();
  std::cout << "All 4 ServoController C++ unit test suites passed." << std::endl;
  return 0;
}

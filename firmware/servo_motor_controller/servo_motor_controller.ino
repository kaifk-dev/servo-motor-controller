#include <Arduino.h>
#include <Servo.h>

#include "controller_logic.h"

// Pin Configuration (Arduino Uno R3)
constexpr uint8_t PIN_SERVO_PWM = 9;     // Timer1 hardware PWM pin
constexpr uint8_t PIN_POT_ANALOG = A0;   // 10k potentiometer wiper
constexpr uint8_t PIN_MODE_BUTTON = 2;   // Push button wired to GND (INPUT_PULLUP)
constexpr uint8_t PIN_STATUS_LED = LED_BUILTIN;  // Pin 13: ON in Auto Sweep mode

// Servo Limits & Non-Blocking Timing Configuration
ControllerConfig buildConfig() {
  ControllerConfig cfg = defaultControllerConfig();
  cfg.minAngle = 10;              // Safe lower mechanical limit (0..180)
  cfg.maxAngle = 170;             // Safe upper mechanical limit (0..180)
  cfg.smoothingStepDeg = 2;       // Max degrees moved per sample tick
  cfg.sweepStepDeg = 2;           // Degrees moved per sweep tick
  cfg.sampleIntervalMs = 20;      // 50 Hz potentiometer sampling & smoothing
  cfg.sweepIntervalMs = 25;       // 40 Hz sweep update rate
  cfg.debounceDelayMs = 50;       // 50 ms button debounce filter
  cfg.serialLogIntervalMs = 500;  // 2 Hz periodic Serial telemetry
  return cfg;
}

Servo sg90Servo;
ServoController controller(buildConfig());

void printStatus(const TickResult& state) {
  Serial.print(F("[Mode: "));
  Serial.print(state.mode == MODE_MANUAL ? F("MANUAL") : F("SWEEP"));
  Serial.print(F("] Target: "));
  Serial.print(state.targetAngle);
  Serial.print(F(" deg | Current: "));
  Serial.print(state.currentAngle);
  Serial.println(F(" deg"));
}

void setup() {
  Serial.begin(115200);

  pinMode(PIN_MODE_BUTTON, INPUT_PULLUP);
  pinMode(PIN_STATUS_LED, OUTPUT);
  digitalWrite(PIN_STATUS_LED, LOW);

  // Safe initialization: write initial midpoint before attaching PWM signal
  sg90Servo.write(controller.currentAngle());
  sg90Servo.attach(PIN_SERVO_PWM, 544, 2400);

  Serial.println(F("=== Arduino Servo Motor Controller Initialized ==="));
  Serial.print(F("Configured Angle Limits: "));
  Serial.print(controller.minAngle());
  Serial.print(F(" - "));
  Serial.print(controller.maxAngle());
  Serial.println(F(" deg"));
  Serial.println(F("Press push button on D2 to toggle MANUAL <-> SWEEP mode."));
}

void loop() {
  const uint32_t nowMs = millis();
  const int16_t rawAdc = static_cast<int16_t>(analogRead(PIN_POT_ANALOG));
  const bool rawButtonPressed = (digitalRead(PIN_MODE_BUTTON) == LOW);

  const TickResult result = controller.tick(nowMs, rawAdc, rawButtonPressed);

  if (result.angleChanged) {
    sg90Servo.write(result.currentAngle);
  }

  if (result.modeChanged) {
    digitalWrite(PIN_STATUS_LED, result.mode == MODE_SWEEP ? HIGH : LOW);
    Serial.print(F(">> Switched operating mode to: "));
    Serial.println(result.mode == MODE_MANUAL ? F("MANUAL (Potentiometer)") : F("AUTO SWEEP"));
  }

  if (result.shouldLogSerial) {
    printStatus(result);
  }
}

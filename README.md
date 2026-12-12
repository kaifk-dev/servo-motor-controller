# Arduino Servo Motor Controller

An embedded C++ **Arduino Uno R3 Servo Motor Controller** featuring smooth potentiometer-driven positioning, non-blocking automatic sweep mode, debounced push-button mode switching, configurable mechanical angle limits, Serial telemetry, Wokwi simulation configuration, and host-side C++ unit tests.

> **Note:** This repository is a rebuilt portfolio version of an earlier Servo Motor Controller project, structured with hardware-decoupled control logic, strict boundary clamping, non-blocking `millis()` scheduling, and automated CI compilation.

---

## Features

- **Manual Potentiometer Mode (`MODE_MANUAL`):** Reads 10-bit ADC values (`0–1023`) from `A0` and maps them to configurable servo angles (`10°–170°` default, within `0°–180°`).
- **Movement Smoothing:** Limits angular change per `20 ms` sample tick (`smoothingStepDeg = 2°`) to prevent sudden mechanical jerks and current spikes.
- **Automatic Sweep Mode (`MODE_SWEEP`):** Smoothly oscillates back and forth between `minAngle` and `maxAngle` using non-blocking `millis()` timing.
- **Debounced Mode Switching:** Momentary push button on `D2` (`INPUT_PULLUP`, active-low) toggles cleanly between `MANUAL` and `SWEEP` with a `50 ms` debounce filter safe against `uint32_t` `millis()` wraparound.
- **Serial Telemetry (`115200` baud):** Reports operating mode, target angle, and current angle at `500 ms` intervals and immediately on mode transitions.
- **Safe Initialization:** Pre-writes midpoint angle before calling `Servo::attach(9, 544, 2400)`.

---

## Hardware Components

| Component | Quantity | Role |
| --- | --- | --- |
| Arduino Uno R3 | 1 | ATmega328P microcontroller & Timer1 PWM generator |
| SG90 Micro Servo Motor | 1 | 50 Hz PWM-controlled rotary actuator |
| 10kΩ Potentiometer | 1 | Analog voltage divider for manual target angle |
| Tactile Push Button | 1 | Mode switch (`MANUAL` ↔ `SWEEP`) |
| Breadboard & Jumper Wires | 1 set | Signal and power distribution |
| Regulated 5V DC Supply (≥1A) | 1 | Dedicated external power for loaded SG90 servo |

---

## Technology Stack

- **Embedded Firmware:** Arduino C++ (`Servo.h`, `Arduino.h`) targeting `arduino:avr:uno`
- **Pure Control Logic:** Standard C++ (`<stdint.h>`) decoupled from AVR/Arduino headers for host testing
- **Simulation:** Wokwi (`simulation/diagram.json` + `simulation/wokwi.toml`)
- **Testing & CI:** `g++` (C++17 `-Wall -Wextra -Werror`), `arduino-cli`, GitHub Actions

---

## Circuit Diagram

![Arduino Uno Servo Motor Controller Wiring Diagram](docs/circuit-diagram.svg)

---

## Wiring Table

| Component | Pin | Connection | Notes |
| --- | --- | --- | --- |
| SG90 Servo | Orange (`PWM`) | Arduino **D9** | Hardware Timer1 PWM output |
| SG90 Servo | Red (`V+`) | **External Regulated +5V Rail** | Do **not** power a loaded servo from Arduino `5V` |
| SG90 Servo | Brown (`GND`) | **Common GND Rail** | Must share ground with Arduino `GND` |
| 10kΩ Potentiometer | `VCC` | Arduino **5V** | Matches ADC `AVCC` reference |
| 10kΩ Potentiometer | `SIG` (Wiper) | Arduino **A0** | 10-bit analog input (`0–1023`) |
| 10kΩ Potentiometer | `GND` | **Common GND Rail** | Analog ground return |
| Push Button | Pin 1 | Arduino **D2** | Uses internal pull-up (`INPUT_PULLUP`) |
| Push Button | Pin 2 | **Common GND Rail** | Pulled `LOW` when pressed |

See [docs/wiring-guide.md](docs/wiring-guide.md) for electrical safety notes, PWM timing math, common ground details, and troubleshooting steps.

---

## System Architecture

```mermaid
flowchart LR
    Pot[10k Potentiometer<br/>A0 Analog] --> Sketch[servo_motor_controller.ino]
    Btn[Mode Push Button<br/>D2 INPUT_PULLUP] --> Sketch
    Sketch -->|millis, rawAdc, btn| Logic[ServoController<br/>controller_logic.cpp]
    Logic -->|map + smooth + debounce| Sketch
    Sketch -->|50 Hz PWM| Servo[SG90 Servo<br/>D9]
    Sketch -->|115200 baud| Serial[Serial Monitor]
```

Separating `controller_logic.h` and `controller_logic.cpp` from `<Arduino.h>` allows the exact same mapping, smoothing, debouncing, and state-machine code to run on both the ATmega328P microcontroller and native host C++ test suites.

---

## Project Structure

```text
servo-motor-controller/
├── .github/workflows/ci.yml                      # Host C++ tests, Wokwi/SVG check & arduino-cli compile
├── docs/
│   ├── circuit-diagram.svg                       # Custom SVG wiring schematic
│   └── wiring-guide.md                           # Pinout, PWM timing & electrical safety notes
├── firmware/
│   └── servo_motor_controller/
│       ├── controller_logic.cpp                  # Pure mapping, smoothing, debouncing & sweep logic
│       ├── controller_logic.h
│       └── servo_motor_controller.ino            # Arduino Uno sketch wiring hardware & Serial telemetry
├── simulation/
│   ├── diagram.json                              # Wokwi Uno + SG90 + Potentiometer + Push Button
│   └── wokwi.toml                                # Firmware binary path config for Wokwi VS Code
├── tests/
│   └── test_controller_logic.cpp                 # Host C++17 unit test suite
├── screenshots/.gitkeep
└── README.md
```

---

## Firmware Explanation

1. **ADC Mapping (`mapPotentiometerToAngle`):** Clamps `rawAdc` to `[0, 1023]` and applies rounded integer scaling across `[minAngle, maxAngle]`.
2. **Angle Smoothing (`smoothServoAngle`):** Steps `currentAngle` toward `targetAngle` by at most `smoothingStepDeg` per `20 ms` tick without overshooting.
3. **Debouncing (`DebounceButton`):** Requires `rawPressed` to remain stable for `debounceDelayMs` (`50 ms`) before emitting a single rising-edge toggle event, using unsigned subtraction `(uint32_t)(nowMs - lastDebounceTimeMs_)` for rollover safety.
4. **Non-Blocking Loop (`ServoController::tick`):** Drives ADC sampling (`20 ms`), sweep stepping (`25 ms`), and Serial telemetry (`500 ms`) independently without `delay()`.

---

## Installation & Compilation

### 1. Run Host C++ Unit Tests

```bash
g++ -std=c++17 -Wall -Wextra -Werror firmware/servo_motor_controller/controller_logic.cpp tests/test_controller_logic.cpp -o test_runner
./test_runner
```

### 2. Compile with Arduino CLI (Arduino Uno)

```bash
arduino-cli core update-index
arduino-cli core install arduino:avr
arduino-cli lib install Servo
arduino-cli compile --fqbn arduino:avr:uno --warnings all --output-dir build/arduino.avr.uno firmware/servo_motor_controller
```

### 3. Upload to Physical Arduino Uno

```bash
arduino-cli upload -p COM3 --fqbn arduino:avr:uno --input-dir build/arduino.avr.uno
arduino-cli monitor -p COM3 -c baudrate=115200
```

*(Replace `COM3` with your board's serial port, e.g. `/dev/ttyACM0` on Linux.)*

---

## Wokwi Simulation Instructions

1. **Via VS Code (Wokwi Extension):**
   - Compile the firmware using the `arduino-cli compile --output-dir build/arduino.avr.uno ...` command above so `build/arduino.avr.uno/servo_motor_controller.ino.hex` and `.elf` match `simulation/wokwi.toml`.
   - Open `simulation/diagram.json` in VS Code with the Wokwi Simulator extension and press **Start Simulation**.
2. **Via Wokwi Web (`wokwi.com`):**
   - Create a new **Arduino Uno** project, copy the files from `firmware/servo_motor_controller/` into the project tabs, and paste `simulation/diagram.json` into the `diagram.json` tab.
   - Start the simulation, rotate the potentiometer slider, click the green `MODE` button, and inspect the `Serial Monitor` at `115200` baud.

---

## Actual Test & Compilation Results

- **Host C++ Unit Tests (`g++ -std=c++17 -Wall -Wextra -Werror`):** Compiled with zero warnings and passed all 4 test groups (`testAngleMappingAndClamping`, `testSmoothingStepLimits`, `testButtonDebouncingAndRollover`, `testControllerModeTransitionsAndSweep`).
- **Arduino Uno Sketch Compilation (`arduino-cli 1.6.0`, `arduino:avr@1.8.8`, `Servo@1.3.0`):**
  - Compiled `firmware/servo_motor_controller` for `arduino:avr:uno` with zero project warnings.
  - **Program storage space:** `4,876 bytes` (`15%` of `32,256` bytes maximum).
  - **Dynamic memory (SRAM):** `279 bytes` (`13%` of `2,048` bytes maximum, leaving `1,769` bytes for local variables).
- **Asset Validation:** Verified `simulation/diagram.json` (`4` parts, `8` connections), `simulation/wokwi.toml`, and `docs/circuit-diagram.svg` XML parsing.
- **Wokwi Simulation Execution:** Configuration files are validated; interactive Wokwi runtime execution is **pending** (requires Wokwi IDE/web runtime).
- **Physical Hardware Verification:** **Pending** — no physical Arduino Uno board was attached during verification (`arduino-cli board list` reported `No boards found`).

---

## Known Limitations

- **Single-Axis Control:** Firmware targets one SG90 servo on Timer1 pin `D9`.
- **Volatile Configuration:** Custom angle limits (`minAngle`, `maxAngle`) are compile-time constants in `buildConfig()` rather than persisted in EEPROM.
- **Open-Loop Positioning:** Standard SG90 hobby servos do not expose internal potentiometer feedback to the microcontroller, so position tracking assumes the actuator keeps pace with `smoothingStepDeg`.

---

## Future Improvements

- Add interactive Serial command parsing (e.g., `SET MIN 15`, `SET MAX 165`, `MODE SWEEP`) with EEPROM persistence.
- Support multi-servo pan/tilt control using `D9` and `D10` with a dual-axis joystick.
- Add an I2C OLED display (`SSD1306`) showing live angle bar graphs alongside Serial telemetry.

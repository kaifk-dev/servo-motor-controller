# Hardware Wiring & Electrical Guide

## Bill of Materials

| Component | Quantity | Notes |
| --- | --- | --- |
| Arduino Uno R3 | 1 | ATmega328P microcontroller board |
| SG90 Micro Servo Motor | 1 | 4.8V–6.0V operating voltage, ~180° rotation |
| 10kΩ Linear Potentiometer | 1 | 3-terminal rotary voltage divider |
| Tactile Push Button | 1 | Momentary normally-open switch |
| Solderless Breadboard | 1 | Half-size or full-size breadboard |
| Male-to-Male Jumper Wires | ~10 | Color-coded for power, ground, and signals |
| Regulated 5V DC Power Supply | 1 | Recommended (≥1A) for servo power under mechanical load |

---

## Pin Connection Table

| Component | Component Pin | Arduino Uno Pin / Rail | Wire Color | Function |
| --- | --- | --- | --- | --- |
| SG90 Servo | Signal (Orange/Yellow) | **D9** (`~PWM`) | Orange | 50 Hz servo PWM control signal |
| SG90 Servo | VCC / `V+` (Red) | **External Regulated +5V Rail** | Red | Actuator power supply |
| SG90 Servo | GND (Brown/Black) | **Common GND Rail** | Black / Brown | Ground return |
| 10kΩ Potentiometer | Outer Pin 1 (`VCC`) | **Arduino 5V** | Red | Analog reference top voltage |
| 10kΩ Potentiometer | Middle Wiper (`SIG`) | **A0** | Green | 0–5V analog voltage input |
| 10kΩ Potentiometer | Outer Pin 2 (`GND`) | **Common GND Rail** | Black | Analog reference ground |
| Push Button | Terminal 1 | **D2** (`INPUT_PULLUP`) | Blue | Active-low mode toggle |
| Push Button | Terminal 2 | **Common GND Rail** | Black | Pull-to-ground on press |
| External 5V Supply | `GND` (0V) | **Arduino `GND`** (via Common Rail) | Black | Mandatory shared signal reference |

---

## Electrical Safety & Power Supply Guidance

1. **Do Not Power a Loaded Servo from the Arduino 5V Pin:** An SG90 servo draws modest idle current (~10–20 mA), but stall or rapid direction-reversal current spikes can exceed 500–750 mA. Drawing this directly through the Arduino Uno's USB polyfuse or onboard linear voltage regulator can cause brownouts, microcontroller resets, or regulator overheating.
2. **Use an External Regulated 5V Supply:** Connect a dedicated regulated 5V DC supply (≥ 1 A) across the breadboard `+5V` and `GND` rails to power `SG90 V+`. Keep the potentiometer on the Arduino `5V` pin so its voltage tracks the ATmega328P's `AVCC` ADC reference cleanly.
3. **Mandatory Common Ground:** Connect the negative (`GND`) terminal of the external 5V supply directly to an Arduino `GND` pin via the breadboard ground rail. Without a shared ground reference, the `D9` PWM waveform has no valid return path and the servo will jitter or ignore commands.
4. **Verify Polarity Before Powering:** Reversing `V+` and `GND` on an SG90 servo can permanently damage its internal H-bridge driver IC.

---

## Analog-to-Angle Mapping & Servo PWM Timing

### 10-Bit ADC to Angle Conversion

The Arduino Uno R3 uses a 10-bit ADC on `A0`, producing integer readings from `0` (0V) to `1023` (5V). `mapPotentiometerToAngle()` maps `rawAdc` into configurable `[minAngle, maxAngle]` bounds (default `10°`–`170°` to avoid straining mechanical end-stops):

$$\text{angle} = \text{minAngle} + \left\lfloor \frac{\text{adc} \times (\text{maxAngle} - \text{minAngle}) + 511}{1023} \right\rfloor$$

### Servo PWM Timing

Standard hobby servos like the SG90 expect a **50 Hz** pulse train (**20 ms** period), where the **pulse width** encodes the target shaft angle:
- **~544 µs – 1000 µs:** Near `0°` end-stop
- **~1500 µs:** Center neutral (`90°`)
- **~2000 µs – 2400 µs:** Near `180°` end-stop

The firmware attaches `Servo` on hardware Timer1 pin `D9` with explicit bounds (`sg90Servo.attach(9, 544, 2400)`) and smooths sudden target jumps (`smoothingStepDeg = 2°` every `20 ms`) to reduce mechanical shock and current spikes.

---

## Troubleshooting

| Symptom | Likely Cause | Fix |
| --- | --- | --- |
| Servo jitters uncontrollably or Arduino resets | Servo powered from USB/5V pin under load, or missing common GND | Move `SG90 V+` to external regulated 5V supply and link supply `GND` to Arduino `GND`. |
| Servo ignores potentiometer | Wiper connected to wrong analog pin or loose breadboard jumper | Verify middle potentiometer pin goes to `A0` and outer pins go to `5V` and `GND`. |
| Button toggles multiple times per press | Electrical contact bounce | Keep `debounceDelayMs >= 50` in `buildConfig()` and verify button connects `D2` to `GND`. |
| Serial Monitor shows garbled characters | Baud rate mismatch | Set Serial Monitor baud rate to **115200**. |
| Servo buzzes at `0°` or `180°` | Mechanical end-stop reached | Keep default safe limits (`minAngle = 10`, `maxAngle = 170`) or tune to your SG90 unit. |

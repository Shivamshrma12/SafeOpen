# Power Requirements & Distribution

Reliable power delivery is critical when combining a camera module, an ultrasonic sensor, and an inductive servo actuator.

## Estimated Current Budget (Nominal / Peak)

Values below are typical component datasheet estimates used for power supply sizing (not measured prototype telemetry).

| Load | Rail Voltage | Typical Current | Peak Current | Supply Source |
|---|---|---|---|---|
| Arduino Uno R3 | `5 V` | ~50 mA | ~80 mA | USB or regulated `5 V` pin |
| HC-SR04 Ultrasonic | `5 V` | ~15 mA | ~20 mA | Arduino `5 V` rail |
| SSD1306 OLED (128×64) | `5 V` / `3.3 V` | ~10 mA | ~25 mA | Arduino `5 V` (or `3.3 V`) |
| 4× Indicator LEDs | `5 V` | ~40 mA | ~55 mA | Arduino GPIOs (`220 Ω` each) |
| ESP32-CAM (OV2640 active) | `5 V` (regulated onboard to 3.3 V) | ~180 mA | ~350–500 mA | External regulated `5 V` |
| Servo Motor (SG90) | `5 V` | ~100–250 mA | ~650–800 mA (stall) | **External regulated `5 V` only** |
| Servo Motor (MG996R alt.) | `5 V`–`6 V` | ~250–500 mA | ~1.8–2.5 A (stall) | **External regulated `5 V` only** |

## Recommended Power Topology

- **SG90 build:** External regulated `5 V`, **2 A** minimum supply + `470 µF` decoupling capacitor across the servo power leads.
- **MG996R build:** External regulated `5 V`, **3 A–4 A** supply + `1000 µF` decoupling capacitor across the servo power leads.
- Power the **Arduino Uno** via USB during bench debugging (or via the regulated `5 V` rail after unplugging USB, per Uno power-sharing guidance) and connect all grounds together.
- **Never** draw servo power through an Arduino GPIO pin, a breadboard USB splitter with thin jumper leads, or the Arduino Uno onboard `5 V` linear regulator (which overheats and resets the board during servo stalls).

## Brownout Mitigation

1. Use short, thicker-gauge (`22 AWG` or heavier) wires for the external `5 V` and `GND` servo bus.
2. Add a `470 µF`–`1000 µF` electrolytic capacitor (plus optional `0.1 µF` ceramic capacitor) close to the servo header and another near the ESP32-CAM `5 V` input.
3. Firmware smoothly ramps the servo angle in configurable steps (`SERVO_STEP_DEG = 2°` every `15 ms`) instead of commanding abrupt full-torque jumps whenever moving between unlocked and restricted positions.
4. Both MCUs enable hardware watchdogs (`WDTO_2S` on Uno, `esp_task_wdt` on ESP32-CAM) for recovery if an electrical transient causes a hang.

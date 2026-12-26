# Hardware Components List (Bill of Materials)

The table below lists the components required to assemble the SAFEOPEN bench-scale prototype. No physical assembly has been tested in this repository yet; specifications are based on standard manufacturer ratings.

## Core Electronic Components

| # | Component | Recommended Spec | Qty | Purpose |
|---|---|---|---|---|
| 1 | Arduino Uno R3 (or Nano) | `ATmega328P`, 5 V logic, 16 MHz | 1 | Primary safety controller: ultrasonic sensing, state machine, servo, OLED, LEDs |
| 2 | ESP32-CAM + ESP32-CAM-MB | AI-Thinker, OV2640, 4 MB PSRAM, CH340 USB programmer | 1 | Camera capture and optional Edge Impulse vehicle detection |
| 3 | HC-SR04 Ultrasonic Sensor | 5 V DC, 2 cm–400 cm range, 15° beam | 1 | Primary proximity and closing-speed sensing |
| 4 | Servo Motor | SG90 (light acrylic/cardboard model door) or MG996R (heavier rig) | 1 | Mechanical door-lock / swing-restriction actuator |
| 5 | OLED Display | 0.96" SSD1306, 128×64, I2C (`0x3C`) | 1 | Passenger-facing status, distance, and alert readout |
| 6 | Indicator LEDs | 5 mm Green, Amber, Red, Blue (optional lock LED) | 4 | Immediate peripheral state indication |
| 7 | Current-Limiting Resistors | `220 Ω` (1/4 W) | 4 | Series resistors for indicator LEDs |
| 8 | Voltage Divider Resistors | `1 kΩ` and `2 kΩ` (or 4-ch bidirectional level shifter) | 1 set | Steps Arduino TX (`5 V`) down to ESP32-CAM RX (`3.3 V`) |
| 9 | Optional Active Piezo Buzzer | 5 V active buzzer | 1 | Optional audible alarm for `DANGER` state |
| 10 | Optional Momentary Push Button | Tactile SPST | 1 | Optional bench test / acknowledge input (`D8`, `INPUT_PULLUP`) |

## Power & Mechanical Components

| # | Component | Recommended Spec | Qty | Purpose |
|---|---|---|---|---|
| 11 | Regulated 5 V External Supply | 5 V DC, ≥ 2 A (buck converter or bench PSU) | 1 | Dedicated rail for servo motor and ESP32-CAM peak current |
| 12 | Decoupling Capacitor | `470 µF`–`1000 µF`, ≥ 10 V electrolytic | 1 | Absorbs servo inrush spikes across external 5 V and GND |
| 13 | Breadboard & Jumper Wires | Male-male, male-female, female-female | 1 kit | Prototyping interconnections |
| 14 | USB Cables | USB-B (Arduino Uno) + Micro-USB (ESP32-CAM-MB) | 2 | Firmware flashing and serial debug monitoring |
| 15 | Simulated Door Mechanism | Hinged foam-board, acrylic, or wood miniature door with stop arm | 1 | Mechanical bench rig demonstrating servo swing restriction |

## Notes

- **Do not substitute a 3.3 V microcontroller directly with an HC-SR04** without a divider on the ECHO pin. Arduino Uno operates natively at 5 V and reads HC-SR04 directly.
- **Avoid low-current USB ports** for the ESP32-CAM during flashing or Wi-Fi/camera spikes; the `ESP32-CAM-MB` adapter simplifies flashing, but external regulated 5 V supply is strongly recommended during combined operation.

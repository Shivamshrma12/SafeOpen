# Wiring Diagram & Interconnection Guide

This guide documents all electrical connections for the SAFEOPEN prototype. Verify power rails with a multimeter before attaching the Arduino Uno or ESP32-CAM.

## Electrical Architecture Diagram

```text
                       +-----------------------------------+
                       |  External Regulated 5V PSU (>=2A) |
                       |  + 470uF-1000uF Bulk Cap          |
                       +----------+------------+-----------+
                                  | +5V        | GND (COMMON GROUND)
          +-----------------------+-------+    +----------------------+
          |                               |                           |
          | +5V (Servo Rail)              | +5V (VIN/5V)              | GND
          v                               v                           v
  +---------------+               +---------------+           +---------------+
  | Servo Motor   |               |  ESP32-CAM    |           |  Arduino Uno  |
  | (SG90/MG996R) |<-- D9 (PWM) --|  (AI-Thinker) |           |  (ATmega328P) |
  +---------------+               |  3.3V Logic   |           |  5V Logic     |
                                  +---+-------+---+           +---+-------+---+
                                      |       |                   |       |
            GPIO14 (TX, 3.3V) --------+       |                   |       |
                direct (3.3V > 3.0V VIH)      +------> D10 (RX) --+       |
                                                                          |
            D11 (TX, 5V) -----------------> [1 kOhm] ----+---> GPIO13 (RX)|
                                                         |                |
                                                     [2 kOhm]             |
                                                         |                |
                                                        GND <-------------+

  Arduino Uno Peripherals (all share Common GND):
    HC-SR04 Ultrasonic : VCC -> Uno 5V, GND -> GND, TRIG -> D6, ECHO -> D7
    SSD1306 OLED (I2C) : VCC -> Uno 5V*, GND -> GND, SDA -> A4, SCL -> A5
    LEDs (via 220 Ohm) : Green -> D2, Amber -> D3, Red -> D4, Lock LED -> D12
    Optional Buzzer    : (+) -> D5, (-) -> GND
    Optional Button    : One leg -> D8 (INPUT_PULLUP), Other leg -> GND

  * Confirm whether your SSD1306 breakout accepts 5V or 3.3V VCC; most 4-pin
    I2C modules include an onboard 3.3V regulator.
```

## Critical Safety Checks Before Powering On

1. **Common Ground:** Connect `GND` of the external 5 V supply, Arduino Uno `GND`, ESP32-CAM `GND`, servo `GND`, HC-SR04 `GND`, and OLED `GND` together. Floating grounds cause garbled UART frames and erratic servo motion.
2. **Servo Power Isolation:** Never connect the servo red `+5V` wire to an Arduino GPIO pin or the Uno onboard `5V` header. Inductive stalls draw 600 mA–2 A and can brown out or damage the ATmega328P.
3. **5 V → 3.3 V UART Level Shifting:** Arduino `D11` transmits `5 V`. Connecting it directly to ESP32-CAM `GPIO13` exceeds the ESP32 absolute maximum rating (`3.6 V`). Always install the resistive voltage divider below:
   ```text
   Arduino D11 (TX, 5V) ---[ 1 kOhm ]---+--- ESP32-CAM GPIO13 (RX, ~3.33V)
                                        |
                                    [ 2 kOhm ]
                                        |
                                       GND
   ```
   A standard bidirectional BSS138 level shifter (HV = 5 V, LV = 3.3 V) is an equally good alternative.
4. **LED Current Limiting:** Place a `220 Ω` resistor in series with every indicator LED to limit pin current to ~10–14 mA (well under the ATmega328P 20 mA recommended continuous pin limit).
5. **Flashing Separation:** Disconnect the UART jumper wires on `GPIO14`/`GPIO13` if you encounter interference while seating the ESP32-CAM onto the `ESP32-CAM-MB` programmer shield.

See [wiring_block_diagram.png](../assets/diagrams/wiring_block_diagram.png) for a graphical block diagram.

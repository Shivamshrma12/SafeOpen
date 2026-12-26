# Limitations & Automotive Safety Constraints

Honest engineering disclosure of current prototype boundaries:

## Hardware & Sensing Limitations

1. **Bench-Scale Range Only:** The `HC-SR04` ultrasonic sensor has a nominal `2 cm–400 cm` range and ~15° cone. Prototype thresholds (`80 cm` danger, `180 cm` warning) are scaled for a tabletop demonstration rig and **cannot** detect highway-speed vehicles in time.
2. **Environmental Sensitivity:** Ultrasonic measurements degrade in heavy rain, wind turbulence, snow, mud occlusion, or against sound-absorbing angled surfaces.
3. **No Trained Vision Model Included:** Out of the box, the ESP32-CAM firmware runs in `UNAVAIL` inference mode until a trained Edge Impulse model is exported and compiled in. Real-world lighting (night, glare, fog, rain droplets on the lens) severely impacts visible-light cameras like `OV2640`.
4. **Single-Axis Proximity:** One forward/rear-angled `HC-SR04` has blind zones and cannot measure lateral lane position or track multiple simultaneous vehicles.
5. **SoftwareSerial & Servo Timing:** On Arduino Uno, `SoftwareSerial` briefly masks interrupts while receiving UART bytes at `19200` baud, which can introduce slight servo PWM jitter during frame bursts. Moving to a dual hardware-UART MCU resolves this.

## Mechanical & Safety Limitations

6. **Fixed Prototype Stop Angle:** Restricting the servo at `90°` for `2000 ms` is a configurable demonstration parameter for a miniature model door. **It does not represent a universally safe opening angle for real vehicles**—even a partially opened door can strike a cyclist in a narrow lane.
7. **Hobby Servo Torque:** An `SG90` or `MG996R` hobby servo cannot resist an adult forcefully pushing a full-size automotive door.
8. **Emergency Egress:** A real-world vehicle door lock must never trap occupants during a fire, submersion, rollover, or power failure. SAFEOPEN's prototype does not implement crash-sensor override, manual mechanical release certification, or redundant emergency egress interlocks.
9. **Not Certified:** SAFEOPEN is **not** tested against ISO 26262 (functional safety), AEC-Q100 automotive component standards, electromagnetic compatibility (EMC/CISPR 25), or thermal/vibration durability.
10. **No Physical Prototype Data Yet:** Firmware and protocol modules have not yet been flashed onto physical boards or validated against real vehicles, bicycles, or test rigs.

## What Real Automotive Deployment Would Require

- Automotive-grade `24 GHz` or `77 GHz` millimeter-wave radar with Doppler velocity and multi-target tracking.
- Wide-FOV HDR/IR cameras running on a thermally rated automotive SoC.
- Redundant CAN-FD communication with CRC and alive counters.
- Certified electromechanical door-latch hardware with fail-unlocked emergency mechanical override.
- Full ISO 26262 ASIL hazard analysis, fault injection, and closed-track physical validation.

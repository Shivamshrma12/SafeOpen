# Project Overview

**SAFEOPEN – Proactive Vehicle Door Lock and Alert System** is a dual-microcontroller embedded prototype designed to reduce "dooring" incidents—collisions caused when a vehicle occupant opens a door into the path of an approaching cyclist, motorcyclist, or vehicle.

Rather than relying solely on a passive beep or warning light, SAFEOPEN combines:

1. **HC-SR04 ultrasonic proximity sensing** (median-filtered distance + closing-speed estimation).
2. **ESP32-CAM computer vision integration** (OV2640 capture + Edge Impulse classifier adapter).
3. **A hardware-independent C++ safety decision state machine** that fuses sensor inputs with fail-safe handling.
4. **Servo-based mechanical door restriction** alongside clear **OLED and LED passenger alerts**.

## Current Project Status

| Area | Status |
|---|---|
| Modular Arduino Uno firmware (`firmware/arduino_controller/`) | Implemented, not yet flashed/tested on physical hardware |
| Modular ESP32-CAM firmware (`firmware/esp32_camera/`) | Implemented, not yet flashed/tested on physical hardware |
| Edge Impulse vision model adapter | Integration framework implemented; **no trained model bundled** |
| Inter-controller UART protocol & parser | Implemented and verified in host unit tests & simulator |
| Safety decision engine state machine | Implemented and verified across automated scenario tests |
| Physical door rig & field tests | Not yet built or tested |

> **Prototype Notice:** SAFEOPEN is an educational and research prototype built with hobbyist components. It is not a certified automotive safety system and does not guarantee collision prevention.

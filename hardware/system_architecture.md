# Hardware System Architecture

SAFEOPEN distributes sensing, vision processing, and safety actuation across two specialized microcontrollers linked over a supervised UART bus.

## Why a Dual-Controller Architecture?

1. **Deterministic Safety Loop:** Running ultrasonic ranging, safety state evaluation, LED/OLED feedback, and servo PWM on a dedicated **Arduino Uno** isolates real-time door-lock control from memory-heavy camera frame capture and machine-learning inference stalls.
2. **Vision Headroom:** Capturing `QVGA` (`320×240`) RGB565 images and executing neural-network inference requires PSRAM and 32-bit compute provided by the **AI-Thinker ESP32-CAM**, which far exceeds an 8-bit `ATmega328P`.
3. **Graceful Fault Isolation:** If the camera fails to initialize, stalls during frame capture, or loses its UART link, the Arduino controller independently detects the timeout and continues protecting the door using ultrasonic proximity plus fail-safe restriction.

## Subsystem Breakdown

| Subsystem | Controller | Key Hardware | Firmware Module |
|---|---|---|---|
| Range & Approach Sensing | Arduino Uno | HC-SR04 (`D6`/`D7`) | `ultrasonic.h/.cpp` |
| Vision Capture | ESP32-CAM | OV2640 + PSRAM | `camera.h/.cpp` |
| Vehicle Classification | ESP32-CAM | Edge Impulse SDK (optional) | `vehicle_detection.h/.cpp` |
| Inter-Board Link | Both | `UART2` (`GPIO14`/`13`) ↔ `SoftwareSerial` (`D10`/`11`) | `comm_tx.h/.cpp`, `comm_link.h/.cpp` |
| Safety Decision Engine | Arduino Uno | Pure C++ state machine | `safety_logic.h/.cpp` |
| Door-Lock Actuation | Arduino Uno | Servo (`D9`) + external `5 V` | `door_control.h/.cpp` |
| Passenger Interface | Arduino Uno | SSD1306 OLED (`A4`/`A5`), LEDs (`D2`/`D3`/`D4`/`D12`) | `display.h/.cpp`, `alert.h/.cpp` |

## Graphical Reference

- [system_architecture.png](../assets/diagrams/system_architecture.png) — High-level hardware & software block diagram
- [state_machine.png](../assets/diagrams/state_machine.png) — Safety decision state machine
- [wiring_block_diagram.png](../assets/diagrams/wiring_block_diagram.png) — Electrical wiring and level-shifting diagram

## Scaling Beyond the Prototype

For a vehicle-grade redesign, the dual-board Uno + ESP32-CAM architecture would be replaced with a single automotive-qualified SoC/MCU (or dual-redundant CAN-bus nodes), automotive millimeter-wave radar (`24 GHz` or `77 GHz`) for all-weather range/Doppler speed, wide-FOV HDR cameras, and an ISO-rated electromechanical door latch actuator.

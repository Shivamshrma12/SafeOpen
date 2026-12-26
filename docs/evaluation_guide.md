# Technical Overview & Review Guide

This guide summarizes SAFEOPEN's engineering rationale, implementation maturity, constraints, and roadmap in a concise, defensible format for technical reviews.

## 1. Innovation & Core Value

- **Proactive mechanical restriction**, not just a passive warning chime.
- **Safety-first sensor fusion:** Ultrasonic proximity gives fast, lighting-independent distance and closing speed, while the ESP32-CAM adds an optional Edge Impulse classification layer (`vehicle` vs. `no_vehicle`).
- **Explicit degraded/fail-safe state:** Rather than ignoring sensor errors or missing vision models, the state machine enters `DEGRADED` and restricts the door whenever critical sensing is unhealthy.

## 2. Technical Feasibility

- Built entirely on affordable, well-documented open-source hardware (`Arduino Uno`, `ESP32-CAM`, `HC-SR04`, `SG90/MG996R`, `SSD1306`).
- Uses PlatformIO, standard C++, zero paid APIs, and zero cloud dependencies.
- Inter-controller communication uses a simple, checksummed `19200` baud ASCII UART protocol with explicit `5 V → 3.3 V` logic-level protection.

## 3. Road Safety Relevance

- Directly targets dooring collisions involving cyclists, motorcyclists, e-scooters, and passing traffic.
- Addresses blind spots and inattention where passive warnings alone often fail to stop an impulsive door release.

## 4. Core Functionality Snapshot

| Capability | Current Status |
|---|---|
| HC-SR04 median-5 filtering & closing speed | Implemented (not yet hardware-tested) |
| ESP32-CAM OV2640 capture & auto-recovery | Implemented (not yet hardware-tested) |
| Edge Impulse classification adapter | Implemented; **no trained model bundled** |
| Checksummed UART link & timeout detection | Implemented and verified in software tests |
| 5-state safety decision engine (`INIT`, `SAFE`, `WARNING`, `DANGER`, `DEGRADED`) | Implemented and verified in software tests |
| Non-blocking servo ramp & 2 s danger hold | Implemented (not yet hardware-tested) |
| SSD1306 OLED & non-blocking LED alerts | Implemented (not yet hardware-tested) |

## 5. Engineering Discipline

- Modular separation across sensing, vision, communications, decision logic, actuation, and display.
- Pure C++ `safety_logic` and `comm_link` modules compiled independently from Arduino hardware headers.
- Rollover-safe `millis()` timing, zero dynamic heap in protocol parsing, bounded sensor timeouts, and dual hardware watchdogs (`WDTO_2S` / `esp_task_wdt`).
- Conservative documentation: no fabricated hardware measurements, no fake accuracy numbers, and no unverified claims.

## 6. Known Limitations

- Bench-scale `HC-SR04` range (`2 cm–400 cm`) and hobby servo torque are strictly for miniature demonstration, not real vehicle speeds or human push forces.
- Prototype `90°` lock angle is configurable and does not represent a universal real-world safe opening angle.
- No trained ML model is included yet; out-of-the-box firmware honestly reports `UNAVAIL`.
- No ISO 26262 certification, automotive EMC hardening, or crash-egress interlock.

## 7. Scalability & Next Steps

1. Assemble physical test rig and log real timing, distance error, and fault-injection results.
2. Collect dataset and integrate a quantized `int8` Edge Impulse model (`96×96` RGB).
3. Upgrade to `24 GHz`/`77 GHz` FMCW radar, HDR automotive cameras, dual hardware-UART/CAN-FD controllers, and fail-unlocked emergency-egress latch hardware for real-vehicle evolution.

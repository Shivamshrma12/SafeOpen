# SAFEOPEN — Proactive Vehicle Door Lock and Alert System

SAFEOPEN is a modular dual-microcontroller embedded safety prototype designed to reduce **dooring** incidents—collisions caused when a vehicle occupant opens a door into the path of an approaching cyclist, motorcyclist, or passing vehicle.

Unlike passive warning alarms that rely solely on human reaction time, SAFEOPEN fuses **ultrasonic proximity sensing** and an **ESP32-CAM computer vision integration interface** inside a deterministic, fail-safe **C++ state machine** that alerts passengers and proactively restricts a servo-actuated model door mechanism during unsafe or degraded-sensor conditions.

> **Prototype Safety Notice:** SAFEOPEN is an experimental educational/research prototype built with hobbyist components (`Arduino Uno`, `ESP32-CAM`, `HC-SR04`, `SG90/MG996R`, `SSD1306`). It is **not** a certified automotive safety device, is **not** production-ready, and does **not** guarantee accident prevention.

---

## Table of Contents

- [Problem Statement](#problem-statement)
- [Proposed Solution](#proposed-solution)
- [How SAFEOPEN Works](#how-safeopen-works)
- [System Architecture](#system-architecture)
- [Hardware Components](#hardware-components)
- [Software Technologies](#software-technologies)
- [Repository Structure](#repository-structure)
- [Installation & Firmware Compilation](#installation--firmware-compilation)
- [Hardware Wiring Highlights](#hardware-wiring-highlights)
- [Computer Vision Integration (Edge Impulse)](#computer-vision-integration-edge-impulse)
- [Testing & Simulation](#testing--simulation)
- [Expected Demonstration Workflow](#expected-demonstration-workflow)
- [Current Implementation Status](#current-implementation-status)
- [Limitations](#limitations)
- [Future Enhancements](#future-enhancements)
- [Safety Disclaimer](#safety-disclaimer)
- [Acknowledgements](#acknowledgements)
- [License](#license)

---

## Problem Statement

Opening a parked vehicle door without noticing approaching traffic exposes cyclists, two-wheelers, e-scooters, and pedestrians to sudden, high-severity collisions:

- Rear-seat passengers often have limited visibility into blind spots behind the door pillar.
- Human vigilance fluctuates under fatigue, rain, noise, or distraction.
- Passive chimes warn passengers *only after* they begin reaching for or opening the latch.
- Factory active exit-assist systems remain rare on older vehicles, taxis, and shared fleets.

## Proposed Solution

SAFEOPEN combines two complementary sensing layers with proactive mechanical restriction:

1. **HC-SR04 Ultrasonic Proximity Sensing (Arduino Uno):** Fast, lighting-independent distance sensing every `60 ms` with a 5-sample median filter and closing-speed (`cm/s`) estimation.
2. **ESP32-CAM Vision Module (OV2640):** Dedicated 32-bit camera node with a compile-time **Edge Impulse** `vehicle` vs. `no_vehicle` adapter. When no trained model is compiled in, the node honestly reports `UNAVAIL` so the safety engine fails safe.
3. **Fail-Safe Safety Decision Engine (`safety_logic.h/.cpp`):** A pure, hardware-independent C++ state machine with five explicit states (`INIT`, `SAFE`, `WARNING`, `DANGER`, `DEGRADED`), hysteresis, danger lock hold, and recovery debounce.
4. **Proactive Door Restriction & Alerts:** A servo-driven mechanical stop (`0°` unlocked ↔ configurable `90°` bench restriction held for `2000 ms`), `SSD1306` OLED passenger messaging, and distinct color-coded LED blink patterns.

---

## How SAFEOPEN Works

```mermaid
flowchart TD
    Boot["Power-On (INIT)\nServo -> 90 deg Restricted\nWatchdogs Enabled"] --> SenseUS["HC-SR04 Sample (every 60 ms)\n30 ms Timeout + Median-5 Filter\n+ Closing Speed"]
    Boot --> SenseCam["ESP32-CAM Capture (every 250 ms)\nEdge Impulse Inference or UNAVAIL"]
    SenseCam -->|"Checksummed UART\n$SO,DET/HB*XX @ 19200"| Parser["Arduino UART Parser\nXOR-8 Check + 2.5 s Timeout"]
    SenseUS --> FSM["Safety Decision Engine\n(Pure C++ State Machine)"]
    Parser --> FSM
    FSM --> Servo["DoorController\nSmooth Non-Blocking Servo Ramp"]
    FSM --> Display["StatusDisplay\nSSD1306 128x64 OLED"]
    FSM --> Alerts["AlertController\nGreen / Amber / Red / Lock LEDs"]
    FSM --> Log["Serial Diagnostics\nTransitions + 1 Hz Heartbeat"]
```

### Safety Decision State Machine

```mermaid
stateDiagram-v2
    [*] --> INIT
    INIT --> DANGER : Dist <= 80 cm (overrides warmup)
    INIT --> WARNING : Dist <= 180 cm or VEH >= 0.65
    INIT --> DEGRADED : Sensor fault / UNAVAIL / timeout
    INIT --> SAFE : All healthy + clear >= 800 ms

    SAFE --> WARNING : 80 < Dist <= 180 cm / VEH / closing >= 20 cm/s
    SAFE --> DANGER : Dist <= 80 cm or (<= 180 cm & VEH)
    SAFE --> DEGRADED : US fault / Cam err / UNAVAIL / timeout

    WARNING --> DANGER : Dist <= 80 cm or (<= 180 cm & VEH)
    WARNING --> SAFE : Healthy + Dist > 200 cm for 800 ms
    WARNING --> DEGRADED : Sensor / Link fault (when dist clear)

    DANGER --> DANGER : Danger hold active (2000 ms)
    DANGER --> WARNING : Hold expired (recovery debounce)

    DEGRADED --> DANGER : Dist <= 80 cm
    DEGRADED --> WARNING : US warning range
    DEGRADED --> SAFE : All sensors healthy + clear >= 800 ms
```

*`SAFE` is the only state that commands `UNLOCKED`. Every other state (`INIT`, `WARNING`, `DANGER`, `DEGRADED`) keeps the door `LOCKED_RESTRICTED` by default.*

---

## System Architecture

```mermaid
flowchart LR
    subgraph ESP["ESP32-CAM (AI-Thinker, 3.3 V)"]
        CAM["OV2640 Camera\ncamera.cpp"]
        AI["VehicleDetector\nvehicle_detection.cpp\n(Edge Impulse Hook)"]
        TX["UART2 Telemetry TX\ncomm_tx.cpp\nGPIO14 TX / GPIO13 RX"]
        CAM --> AI --> TX
    end

    subgraph UNO["Arduino Uno R3 (ATmega328P, 5 V)"]
        RX["UART Parser\ncomm_link.cpp\nD10 RX / D11 TX"]
        US["HC-SR04 Driver\nultrasonic.cpp\nD6 TRIG / D7 ECHO"]
        FSM["SafetyEngine\nsafety_logic.cpp"]
        DOOR["DoorController\ndoor_control.cpp\nD9 PWM"]
        OLED["StatusDisplay\ndisplay.cpp\nA4 SDA / A5 SCL"]
        LED["AlertController\nalert.cpp\nD2/D3/D4/D12/D5"]
        RX --> FSM
        US --> FSM
        FSM --> DOOR
        FSM --> OLED
        FSM --> LED
    end

    TX -->|"3.3 V direct (19200 baud)"| RX
    RX -.->|"5 V -> 3.3 V divider (PING)"| TX
```

Graphical diagrams are stored in `assets/diagrams/`:

- [system_architecture.png](assets/diagrams/system_architecture.png) — Dual-controller hardware and software overview
- [state_machine.png](assets/diagrams/state_machine.png) — Complete 5-state safety decision engine
- [wiring_block_diagram.png](assets/diagrams/wiring_block_diagram.png) — Power isolation, common ground, and level shifting

---

## Hardware Components

| Component | Recommended Spec | Purpose |
|---|---|---|
| Arduino Uno R3 | `ATmega328P`, 5 V, 16 MHz | Real-time ultrasonic ranging, state machine, servo, OLED, LEDs |
| ESP32-CAM + ESP32-CAM-MB | AI-Thinker, `OV2640`, PSRAM | Camera capture and optional Edge Impulse inference |
| HC-SR04 | 5 V ultrasonic sensor (`2–400 cm`) | Primary proximity and closing-speed sensing |
| Servo Motor | `SG90` (light rig) or `MG996R` (heavier rig) | Door-lock / swing-restriction actuator |
| OLED Display | 0.96" `SSD1306`, 128×64, I2C (`0x3C`) | Passenger-facing status and warnings |
| LEDs & Resistors | Green, Amber, Red, Blue + 4× `220 Ω` | Visual state indicators |
| Level-Shift Divider | `1 kΩ` + `2 kΩ` (or BSS138 shifter) | Steps Arduino `D11` (`5 V`) to ESP32 `GPIO13` (`3.3 V`) |
| External 5 V Supply | Regulated `5 V`, ≥ `2 A` + `470–1000 µF` cap | Dedicated servo & ESP32-CAM power rail |

Full bill of materials: [hardware/components.md](hardware/components.md).

---

## Software Technologies

- **Build System:** PlatformIO (Arduino framework for `atmelavr` and `espressif32`)
- **Firmware Languages:** Embedded C++11/C++14 (no dynamic heap in protocol/decision paths)
- **Libraries:** `Servo`, `Adafruit GFX Library`, `Adafruit SSD1306`, `esp_camera`, optional Edge Impulse Arduino SDK
- **Testing & Simulation:** Python 3 (`pytest`, `pyserial`) + native C++11 unit test runner
- **Diagrams:** Mermaid + `matplotlib` generated PNG/SVG schematics

---

## Repository Structure

```text
SAFEOPEN/
├── README.md
├── LICENSE
├── .gitignore
├── platformio.ini                       # Multi-environment root PlatformIO config
├── firmware/
│   ├── arduino_controller/
│   │   ├── platformio.ini
│   │   ├── include/config.h             # Pins, thresholds, timers, servo angles
│   │   └── src/
│   │       ├── main.cpp                 # Boot, WDT, loop coordinator, logging
│   │       ├── ultrasonic.h/.cpp        # HC-SR04 driver + median-5 filter + speed
│   │       ├── safety_logic.h/.cpp      # Hardware-independent 5-state FSM
│   │       ├── comm_link.h/.cpp         # Zero-heap XOR-8 UART parser
│   │       ├── door_control.h/.cpp      # Smooth non-blocking servo actuator
│   │       ├── display.h/.cpp           # SSD1306 OLED UI (graceful fallback)
│   │       └── alert.h/.cpp             # Non-blocking LEDs & optional buzzer
│   └── esp32_camera/
│       ├── platformio.ini
│       ├── include/config.h             # OV2640 + UART2 pins & AI thresholds
│       └── src/
│           ├── main.cpp                 # Boot, Task WDT (IDF 4/5), 4 Hz loop
│           ├── camera.h/.cpp            # OV2640 driver + PSRAM + auto-retry
│           ├── vehicle_detection.h/.cpp # Edge Impulse adapter (or UNAVAIL)
│           └── comm_tx.h/.cpp           # XOR-8 framed UART2 transmitter
├── communication/
│   ├── protocol.md                      # Physical layer, framing, checksum, timing
│   └── message_format.md                # Field-by-field message specifications
├── hardware/
│   ├── components.md                    # Bill of materials
│   ├── wiring_diagram.md                # ASCII schematic & safety checklist
│   ├── pin_configuration.md             # Non-conflicting pin maps for both boards
│   ├── power_requirements.md            # Current budget & brownout mitigation
│   └── system_architecture.md           # Subsystem responsibilities & scaling
├── ai_model/
│   ├── README.md                        # Honest model status (none bundled)
│   ├── inference_integration.md         # Step-by-step Edge Impulse import guide
│   └── model_requirements.md            # Dataset & ESP32 resource constraints
├── docs/
│   ├── project_overview.md
│   ├── problem_statement.md
│   ├── proposed_solution.md
│   ├── working_principle.md
│   ├── technical_architecture.md
│   ├── advantages.md
│   ├── limitations.md
│   ├── future_scope.md
│   ├── testing_procedure.md
│   ├── demo_video_script.md             # Storyboard (<= 2 min) & filming guide
│   └── evaluation_guide.md              # Technical rationale summary
├── tests/
│   ├── README.md
│   ├── safety_logic_tests/
│   │   ├── test_safety_logic.cpp        # Native C++11 unit tests for firmware code
│   │   └── test_safety_logic.py         # Runnable pytest suite (12 tests)
│   └── sensor_simulation/
│       ├── README.md
│       └── simulate_safeopen.py         # Scenario simulator & serial injector
└── assets/
    ├── diagrams/                        # Architecture, FSM, wiring (PNG + SVG)
    ├── images/                          # Reserved for physical build photos
    └── screenshots/                     # Reserved for serial/model captures
```

---

## Installation & Firmware Compilation

### Prerequisites

- [PlatformIO Core (CLI)](https://platformio.org/install/cli) or VS Code with the PlatformIO IDE extension
- Python 3.10+ (for automated tests and simulator)
- Optional: `pytest` (`pip install pytest`) and `pyserial` (`pip install pyserial`)

### Build Arduino Uno Firmware

```bash
pio run -d firmware/arduino_controller -e uno
```

To flash and monitor (`115200` baud):

```bash
pio run -d firmware/arduino_controller -e uno -t upload -t monitor
```

### Build ESP32-CAM Firmware

```bash
pio run -d firmware/esp32_camera -e esp32cam
```

To flash via `ESP32-CAM-MB` and monitor (`115200` baud):

```bash
pio run -d firmware/esp32_camera -e esp32cam -t upload -t monitor
```

*(You can also build from the repository root using `pio run -e arduino_uno` or `pio run -e esp32cam`.)*

---

## Hardware Wiring Highlights

Read [hardware/wiring_diagram.md](hardware/wiring_diagram.md) and [hardware/pin_configuration.md](hardware/pin_configuration.md) completely before powering up:

- **External Servo Power:** Power the servo from a dedicated regulated `5 V` supply (`≥ 2 A` for SG90, `≥ 3 A` for MG996R). **Never** power the servo from an Arduino GPIO or Uno `5 V` pin.
- **Common Ground:** Connect PSU `GND`, Arduino `GND`, ESP32-CAM `GND`, servo `GND`, and all sensor grounds together.
- **UART Level Shifting:** Connect Arduino `D11` (`5 V` TX) through a `1 kΩ / 2 kΩ` resistor divider (or bidirectional shifter) into ESP32-CAM `GPIO13` (`3.3 V` RX). ESP32-CAM `GPIO14` (`3.3 V` TX) connects to Arduino `D10` (`SoftwareSerial` RX).
- **No Pin Conflicts:** `GPIO13`/`GPIO14` on ESP32-CAM avoid OV2640 camera pins and boot-strapping pins (`GPIO2`, `GPIO12`, `GPIO15`).

---

## Computer Vision Integration (Edge Impulse)

**No trained ML model is bundled in this repository.** Out of the box, `firmware/esp32_camera/` builds cleanly and reports `inf=UNAVAIL`, `lbl=UNK`, `conf=0` over UART so the Arduino fails safe into `DEGRADED`.

To activate real on-device inference:

1. Train a quantized (`int8`) `vehicle` vs. `no_vehicle` model in Edge Impulse (`96×96` RGB recommended).
2. Export as an **Arduino library** `.zip` and extract it under `firmware/esp32_camera/lib/`.
3. Uncomment `-DSAFEOPEN_USE_EDGE_IMPULSE` in `firmware/esp32_camera/platformio.ini`.
4. Confirm class label names in `firmware/esp32_camera/include/config.h` and rebuild.

Full instructions: [ai_model/inference_integration.md](ai_model/inference_integration.md).

---

## Testing & Simulation

Run the automated Python test suite (covers all 10 required scenarios plus UART protocol checksum checks and ultrasonic median filtering):

```bash
python -m pytest tests/safety_logic_tests/test_safety_logic.py -v
```

Run the interactive sensor/protocol simulator:

```bash
python tests/sensor_simulation/simulate_safeopen.py
```

Compile and run the native C++ unit test suite directly against the firmware source files (requires `g++` or `clang++`):

```bash
g++ -std=c++11 -Wall -Wextra -Ifirmware/arduino_controller/src \
    firmware/arduino_controller/src/safety_logic.cpp \
    firmware/arduino_controller/src/comm_link.cpp \
    tests/safety_logic_tests/test_safety_logic.cpp \
    -o test_safety_logic && ./test_safety_logic
```

Detailed test cases and hardware bench validation checklist: [docs/testing_procedure.md](docs/testing_procedure.md).

---

## Expected Demonstration Workflow

1. **Power-On (`INIT`):** Servo immediately moves to restricted angle (`90°`); Amber LED pulses; OLED reads `SELF-CHECK IN PROG.`.
2. **All Clear (`SAFE`):** With healthy vision reporting `NONE` and ultrasonic distance `> 200 cm` past debounce, Green LED lights solid, OLED reads `CLEAR - DOOR UNLOCKED`, and servo smoothly moves to `0°`.
3. **Approaching Object (`WARNING`):** Target enters `80–180 cm` (or closes at `≥ 20 cm/s` within `240 cm`), Amber LED blinks, OLED reads `CHECK TRAFFIC! HOLD`, and servo moves to `90°`.
4. **Immediate Threat (`DANGER`):** Target enters `≤ 80 cm` (or `≤ 180 cm` with confident `VEH`), Red LED blinks rapidly, OLED reads `STOP! DOOR LOCKED`, and servo holds `90°` for at least `2000 ms` after clearance.
5. **Fault Handling (`DEGRADED`):** Disconnecting ultrasonic ECHO, killing the camera link (`> 2500 ms`), or running with `UNAVAIL` inference restricts the door and displays the exact fault reason on the OLED and serial log.

See [docs/demo_video_script.md](docs/demo_video_script.md) for a 2-minute storyboard clearly distinguishing simulation scenes from future hardware footage.

---

## Current Implementation Status

| Feature | Status | Notes |
|---|---|---|
| Arduino Uno modular firmware | Implemented (not hardware-tested) | PlatformIO CLI not installed in this environment |
| ESP32-CAM modular firmware | Implemented (not hardware-tested) | IDF v4/v5 watchdog compatibility included |
| Safety decision engine (5-state FSM) | Implemented & verified (software) | 11/11 C++11 unit tests (`-Wall -Wextra`) + 12/12 `pytest` passed |
| UART protocol & XOR-8 parser | Implemented & verified (software) | Valid framing, CRC rejection, timeout verified in C++ & Python |
| Sensor & UART scenario simulator | Implemented & verified | Supports optional `pyserial` streaming |
| Edge Impulse model adapter | Framework ready | No trained model bundled; reports `UNAVAIL` |
| Native C++ unit tests | Implemented & verified | Passed (`g++ -std=c++11 -Wall -Wextra`) against actual firmware files |
| Physical door rig & field tests | Planned | Not yet assembled or measured |

---

## Limitations

- Bench-scale `HC-SR04` thresholds (`80 cm` / `180 cm`) are **not** suitable for real-world traffic speeds.
- The `90°` / `2000 ms` servo restriction is a configurable demonstration parameter—**not** a universally safe real-world door angle.
- Hobby servos cannot restrain an adult pushing a full-size car door, and this prototype lacks emergency crash-egress overrides.
- `SoftwareSerial` on Arduino Uno can introduce slight servo pulse jitter during incoming UART bursts.
- No trained ML model, ISO 26262 certification, EMC hardening, or physical field data are included yet.

Read the complete analysis in [docs/limitations.md](docs/limitations.md).

---

## Future Enhancements

- Collect labeled side-view data and train/benchmark a quantized Edge Impulse `int8` model.
- Assemble the physical door rig and log real timing, distance error, and fault-injection results.
- Replace `HC-SR04` with `24 GHz`/`77 GHz` FMCW radar for all-weather range and Doppler velocity.
- Migrate to a dual hardware-UART / CAN-FD controller and add a door-handle intent sensor.
- Add vehicle speed/gear monitoring and certified fail-unlocked emergency egress hardware.

---

## Safety Disclaimer

This repository is provided **"AS IS"** for educational, research, and prototyping purposes only. Do **not** install this hardware or firmware on a road-going vehicle or rely on it to protect human life or property.

---

## Acknowledgements

- [PlatformIO](https://platformio.org/) open-source embedded build ecosystem
- [Espressif Systems](https://github.com/espressif/esp32-camera) `esp32-camera` driver
- [Adafruit](https://github.com/adafruit/Adafruit_SSD1306) `Adafruit_SSD1306` and `Adafruit_GFX` libraries
- [Edge Impulse](https://edgeimpulse.com/) embedded machine-learning deployment SDK

---

## License

Released under the [MIT License](LICENSE).

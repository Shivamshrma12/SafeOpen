# SAFEOPEN Test Suite

This directory provides automated software tests and a sensor/protocol simulator so safety logic and UART framing can be verified before physical hardware assembly.

## Contents

| Path | Purpose |
|---|---|
| `safety_logic_tests/test_safety_logic.cpp` | Native C++11 unit test runner compiling directly against the actual firmware files (`safety_logic.cpp` and `comm_link.cpp`). |
| `safety_logic_tests/test_safety_logic.py` | Executable Python `pytest` suite mirroring all 10 required scenarios, hysteresis, approach speed, UART protocol checks, and median filtering. |
| `sensor_simulation/simulate_safeopen.py` | CLI scenario simulator generating valid checksummed `$SO,DET,...*XX` frames, with optional `pyserial` output to an Arduino board. |

## Expected Test Matrix

| ID | Scenario | Expected State | Expected Lock | Expected Reason |
|---|---|---|---|---|
| TC-01 | No vehicle detected (260 cm, healthy) | `SAFE` (after warmup + debounce) | `UNLOCKED` | `CLEAR` |
| TC-02 | Safe distance (250 cm), low/high confidence vision | `SAFE` (< 0.65) / `WARNING` (≥ 0.65) | `UNLOCKED` / `LOCKED_RESTRICTED` | `CLEAR` / `VISION_VEH_WARN` |
| TC-03 | Warning distance (140 cm) | `WARNING` | `LOCKED_RESTRICTED` | `PROXIMITY_WARN` |
| TC-04 | Danger distance (50 cm) / Fused (150 cm + `VEH`) | `DANGER` | `LOCKED_RESTRICTED` | `PROXIMITY_DANGER` / `FUSED_VEH_DANGER` |
| TC-05 | Invalid ultrasonic streak (3×) | `DEGRADED` | `LOCKED_RESTRICTED` | `US_FAULT` |
| TC-06 | Camera initialization failure (`ERR`) | `DEGRADED` | `LOCKED_RESTRICTED` | `CAM_FAULT` |
| TC-07 | Camera inference unavailable (`UNAVAIL`) | `DEGRADED` | `LOCKED_RESTRICTED` | `INF_UNAVAIL` |
| TC-08 | UART communication timeout (> 2500 ms) | `DEGRADED` | `LOCKED_RESTRICTED` | `COMM_TIMEOUT` |
| TC-09 | Recovery after danger clears | `DANGER` (2 s hold) → `WARNING` (0.8 s) → `SAFE` | `LOCKED` → `UNLOCKED` | `DANGER_HOLD` → `RECOVERING` → `CLEAR` |
| TC-10 | Hysteresis band (190 cm) & fast closing (35 cm/s) | `WARNING` | `LOCKED_RESTRICTED` | `PROXIMITY_WARN` / `APPROACHING` |
| TC-11 | UART frame parsing & bad checksum rejection | Valid accepted; bad rejected | — | — |
| TC-12 | Ultrasonic median-5 spike rejection | Single spike ignored (`249.0 cm`) | — | — |

## Running

```bash
# Python test suite
python -m pytest tests/safety_logic_tests/test_safety_logic.py -v

# Interactive simulator output
python tests/sensor_simulation/simulate_safeopen.py

# Native C++ unit tests (requires g++ / clang++ / PlatformIO native)
g++ -std=c++11 -Wall -Wextra -Ifirmware/arduino_controller/src \
    firmware/arduino_controller/src/safety_logic.cpp \
    firmware/arduino_controller/src/comm_link.cpp \
    tests/safety_logic_tests/test_safety_logic.cpp \
    -o test_safety_logic && ./test_safety_logic
```

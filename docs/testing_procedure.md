# Testing Procedure

This guide separates **automated software verification** (available immediately without hardware) from **hardware bench validation** (to be executed once components are assembled).

> **Verification Honesty Note:** No physical hardware tests have been executed in this repository yet. Do not treat simulated test passes as physical hardware performance results.

## 1. Automated Host Verification (Available Now)

### A. Python Automated Suite (`pytest`)

Runs all 10 required safety scenarios plus UART protocol checksum/error-handling and median-filter tests:

```bash
python -m pytest tests/safety_logic_tests/test_safety_logic.py -v
```

### B. Interactive / CLI Sensor Simulator

Replays structured scenarios through the exact state-machine rules and generates valid checksummed `$SO,DET,...*XX` UART frames:

```bash
python tests/sensor_simulation/simulate_safeopen.py
```

To forward simulated ESP32-CAM frames directly into a USB-connected Arduino Uno (`D10` RX via USB-TTL adapter) for bench testing without the camera:

```bash
python tests/sensor_simulation/simulate_safeopen.py --serial COM5 --baud 19200 --scenario danger_recovery
```

### C. Native C++ Unit Tests (Compiles Actual Firmware Files)

When a standard host C++ compiler (`g++`, `clang++`, or PlatformIO `native`) is available:

```bash
g++ -std=c++11 -Wall -Wextra -Ifirmware/arduino_controller/src \
    firmware/arduino_controller/src/safety_logic.cpp \
    firmware/arduino_controller/src/comm_link.cpp \
    tests/safety_logic_tests/test_safety_logic.cpp \
    -o test_safety_logic
./test_safety_logic
```

## 2. Firmware Compilation Check (PlatformIO)

Once PlatformIO CLI (`pio`) is installed:

```bash
pio run -d firmware/arduino_controller -e uno
pio run -d firmware/esp32_camera -e esp32cam
```

Confirm zero compiler errors on both targets before flashing.

## 3. Physical Hardware Bench Validation Checklist

Perform in order after verifying wiring and common ground with a multimeter:

| Test ID | Procedure | Expected Outcome |
|---|---|---|
| HW-01 | Power Arduino Uno alone (no ESP32-CAM, no servo load) | Serial prints boot banner; OLED shows `SAFEOPEN` then `STATE: DEGRADED` (`COMM_TIMEOUT`); servo stays at `90°` |
| HW-02 | Measure Arduino `D11` → divider → ESP32 `GPIO13` voltage | Reads `~3.3 V` DC when idle/HIGH (never `5 V`) |
| HW-03 | Power ESP32-CAM via external `5 V`; check serial monitor (`115200`) | Prints `[CAM] Initialized (...)` and `[AI] No trained Edge Impulse model...` (or `LOADED` if model added) |
| HW-04 | Connect UART link + common GND; hold object at `250 cm` | `link=OK`, `crcErr=0`; with no model, state is `DEGRADED` (door restricted); with loaded model saying `NONE`, state transitions to `SAFE` and servo moves to `0°` |
| HW-05 | Place flat target at `140 cm` (warning zone) | State transitions to `WARNING`; Amber LED blinks; OLED displays `CHECK TRAFFIC! HOLD`; servo at `90°` |
| HW-06 | Move target to `50 cm` (danger zone) | State transitions immediately to `DANGER`; Red LED blinks fast; OLED displays `STOP! DOOR LOCKED`; servo at `90°` |
| HW-07 | Remove target quickly back to `250 cm` | Remains locked for at least `2000 ms` (`DANGER_HOLD`), then clears through debounce (`800 ms`) |
| HW-08 | Unplug `HC-SR04` ECHO wire temporarily | After `3` invalid reads, state enters `DEGRADED` (`US_FAULT`), door stays restricted |
| HW-09 | Disconnect ESP32-CAM TX jumper | After `2500 ms`, `link=TIMEOUT`, state enters `DEGRADED` (`COMM_TIMEOUT`), door stays restricted |
| HW-10 | Unplug OLED I2C SDA before boot | Serial logs `OLED: UNAVAILABLE`; LEDs, ultrasonic, UART, and servo continue operating normally |

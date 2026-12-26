# Technical Architecture

## Firmware Module Map

### Arduino Controller (`firmware/arduino_controller/`)

| Module | Files | Responsibility | Hardware Dependency |
|---|---|---|---|
| Configuration | `include/config.h` | Pin map, thresholds, timers, servo angles | None (compile-time constants) |
| Safety Decision Engine | `src/safety_logic.h/.cpp` | 5-state priority FSM, hysteresis, hold & debounce timers, fail-safe logic | **None** (pure portable C++) |
| UART Protocol Parser | `src/comm_link.h/.cpp` | Zero-heap byte-by-byte parser, XOR-8 checksum verification, counters | **None** (pure portable C++) |
| Ultrasonic Driver | `src/ultrasonic.h/.cpp` | `HC-SR04` trigger/echo with `30 ms` timeout, median-5 filter, velocity | `Arduino.h` |
| Door Lock Actuator | `src/door_control.h/.cpp` | Safe startup angle, deduplicated targets, non-blocking smooth slew | `Arduino.h`, `Servo.h` |
| Alert Controller | `src/alert.h/.cpp` | Non-blocking LED blink patterns & optional buzzer | `Arduino.h` |
| OLED Display | `src/display.h/.cpp` | `SSD1306` 128×64 UI, graceful init failure fallback | `Wire.h`, `Adafruit_SSD1306` |
| Coordinator | `src/main.cpp` | Boot, watchdog (`WDTO_2S`), polling loop, serial transition logging | `Arduino.h`, `SoftwareSerial.h`, `avr/wdt.h` |

### ESP32-CAM Vision Module (`firmware/esp32_camera/`)

| Module | Files | Responsibility | Hardware Dependency |
|---|---|---|---|
| Configuration | `include/config.h` | OV2640 pin map, `UART2` pins, timing, confidence threshold | None |
| Camera Driver | `src/camera.h/.cpp` | `esp_camera_init`, PSRAM fallback, frame pool return, auto-recovery | `esp_camera.h` |
| Vehicle Detector | `src/vehicle_detection.h/.cpp` | Edge Impulse adapter (RGB565 callback) or honest `UNAVAIL` fallback | `esp_camera.h` (+ optional EI lib) |
| Telemetry TX | `src/comm_tx.h/.cpp` | XOR-8 framed `DET`/`HB` transmitter and `PING` listener on `UART2` | `HardwareSerial.h` |
| Coordinator | `src/main.cpp` | Init, task watchdog (`IDF v4/v5` compatible), 4 Hz capture loop | `esp_task_wdt.h` |

## Reliability & Safety Mechanisms

- **Non-blocking main loops:** Neither controller uses long `delay()` calls inside `loop()`. Servo ramping, LED blinking, OLED refresh, heartbeats, and ultrasonic scheduling all run via rollover-safe `millis()` arithmetic.
- **Rollover-safe timers:** Deadline comparisons use signed subtraction (`int32_t(deadline - now) > 0`), remaining correct across the 49.7-day `uint32_t millis()` wraparound.
- **Zero dynamic heap in hot paths:** The UART parser and safety state machine allocate zero heap memory (`String` is avoided entirely in protocol parsing).
- **Watchdog supervision:** `WDTO_2S` on Arduino Uno and `10 s` task watchdog on ESP32-CAM recover automatically from unexpected lockups.
- **Graceful peripheral degradation:** Missing OLED does not halt execution; camera init failure triggers periodic retries (`3 s` backoff) while reporting `ERR` over UART.

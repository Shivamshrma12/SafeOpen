# Working Principle

## Step-by-Step Operational Flow

1. **Fail-Safe Startup (`INIT`)**
   - On power-up, the Arduino Uno immediately positions the servo at the restricted angle (`90°`), initializes LEDs, ultrasonic sensor, `SoftwareSerial`, and OLED display (continuing safely even if the OLED is disconnected), and enables a 2-second hardware watchdog.
   - During the `500 ms` warm-up window, the door stays restricted unless an immediate close-range proximity threat demands `DANGER`.

2. **Periodic Data Acquisition**
   - Every `60 ms`, the Arduino triggers the `HC-SR04` sensor with a bounded `30 ms` echo timeout, validates the distance against `[2 cm, 400 cm]`, updates the 5-sample median filter, and computes closing velocity (`prevFiltered - currentFiltered`) / `dt`.
   - Independently, every `250 ms`, the ESP32-CAM captures a frame, runs the Edge Impulse classifier (if compiled in) or reports `UNAVAIL`, and sends a checksummed ASCII frame (`$SO,DET,...*XX\n`) over `UART2` at `19200` baud.

3. **State Evaluation (`SafetyEngine::evaluate`)**
   Evaluated in strict safety-first priority order:
   1. **Proximity Danger:** Valid ultrasonic reading `≤ 80 cm` → `DANGER` (`LOCKED_RESTRICTED`, reset `2000 ms` hold timer).
   2. **Fused Vehicle Danger:** Valid ultrasonic reading `≤ 180 cm` **and** confident vision `VEH` (`≥ 0.65`) → `DANGER` (`LOCKED_RESTRICTED`, reset `2000 ms` hold timer).
   3. **Danger Hold:** While the `2000 ms` hold timer is active, stay in `DANGER` so the door does not unlock immediately after a passing vehicle clears the narrow beam.
   4. **Warning Triggers:** Valid ultrasonic in `(80 cm, 180 cm]` (or `≤ 200 cm` when recovering, via `20 cm` hysteresis), confident vision `VEH` at longer range, or closing speed `≥ 20 cm/s` within `240 cm` → `WARNING` (`LOCKED_RESTRICTED`).
   5. **Degraded / Fail-Safe:** Invalid ultrasonic streak, UART link timeout (`> 2500 ms`), camera error, or unavailable/errored inference → `DEGRADED` (`LOCKED_RESTRICTED` by default).
   6. **Clear & Recovery Debounce:** Only when *all* sensors are healthy and clear for `800 ms` continuously does the engine transition to `SAFE` (`UNLOCKED`).

4. **Actuation & Alerts**
   - `DoorController` steps the servo smoothly (`2°` every `15 ms`) only when the target angle differs from the current angle.
   - `AlertController` drives non-blocking blink patterns across Green (`SAFE`), Amber (`INIT`/`WARNING`/`DEGRADED`), Red (`DANGER`/`DEGRADED`), and Blue (`LOCKED_RESTRICTED`) LEDs (plus optional buzzer).
   - `StatusDisplay` updates the SSD1306 OLED immediately on state changes and every `250 ms` otherwise.
   - Serial logs fire on every state transition and on a `1000 ms` heartbeat.

5. **Automatic Recovery**
   - Once the approaching object clears beyond `200 cm` (hysteresis boundary), the `2000 ms` hold expires, vision reports healthy `NONE`, and the `800 ms` recovery debounce finishes, the system smoothly returns to `SAFE` and unlocks the door.

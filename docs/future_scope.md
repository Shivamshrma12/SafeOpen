# Future Scope & Enhancements

Planned engineering upgrades beyond the current bench-scale prototype:

## Short-Term Prototype Upgrades

1. **Train & Benchmark Edge Impulse Model:** Collect a side-view dataset covering bicycles, two-wheelers, cars, pedestrians, and empty scenes across multiple lighting conditions; integrate via `ai_model/inference_integration.md` and publish real on-device confusion matrix and latency logs.
2. **Physical Rig Assembly & Validation:** Build the hinged demonstration door, flash both firmwares via PlatformIO, and record measured servo response latency, ultrasonic accuracy, and fault-recovery logs.
3. **Dual Hardware-UART Migration:** Replace Arduino Uno with an Arduino Mega, STM32, or ESP32 controller to eliminate `SoftwareSerial` interrupt overhead and gain extra RAM/Flash headroom.
4. **Door Handle / Latch Intent Switch:** Add a capacitive touch sensor or micro-switch on the handle so the system alerts aggressively when a passenger actually reaches for the door while a threat is present.

## Medium-Term Engineering Enhancements

5. **Radar Integration (`24 GHz` FMCW):** Replace or augment the `HC-SR04` with a compact radar module (e.g., mmWave presence/velocity sensor) for longer range, true Doppler closing speed, and weather immunity.
6. **Multi-Zone Sensing:** Extend monitoring across both rear and front doors on both curbside and roadside flanks using a shared bus topology.
7. **Adaptive Hold Duration:** Scale the lock hold time dynamically using measured closing velocity instead of a fixed `2000 ms` hold timer.
8. **Emergency Override & Cabin Power Supervision:** Add a hardware fail-release mechanism triggered on vehicle ignition-loss/crash detection and low-voltage battery brownout monitoring.

## Long-Term Product Path

9. **Vehicle Bus Integration (CAN):** Read vehicle speed (`0 km/h` stationary check), gear position (`PARK`), and hazard-light state so door monitoring activates automatically when parked or dropping off passengers.
10. **Automotive Safety Compliance Roadmap:** Transition from hobby components to AEC-Q100 electronics, formal ISO 26262 HARA analysis, environmental sealing (IP67 sensor housings), and controlled proving-ground testing.

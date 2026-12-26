# Sensor Simulation Guide

`simulate_safeopen.py` replays synthetic ultrasonic readings and ESP32-CAM detection telemetry through SAFEOPEN's safety decision rules and prints exact XOR-8 checksummed UART frames.

> **Disclaimer:** Output from this tool is **simulated software data**, not physical sensor measurements or trained computer-vision predictions.

## Run All Scenarios

```bash
python tests/sensor_simulation/simulate_safeopen.py
```

## Run One Scenario

```bash
python tests/sensor_simulation/simulate_safeopen.py --scenario danger_recovery
```

Available scenarios:
- `safe_clear`
- `warning_zone`
- `danger_recovery`
- `invalid_ultrasonic`
- `camera_init_fail`
- `inference_unavailable`
- `comm_timeout`

## Stream Simulated Frames to Physical Arduino Hardware

Connect a USB-to-TTL serial adapter (`3.3 V` or `5 V`) TX pin to Arduino Uno `D10` (`SoftwareSerial` RX) with shared `GND`, then run:

```bash
python tests/sensor_simulation/simulate_safeopen.py --serial COM5 --baud 19200 --scenario danger_recovery
```

This lets you bench-test the Arduino ultrasonic, OLED, LED, and servo behavior end-to-end before wiring the ESP32-CAM.

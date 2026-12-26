# AI Model Directory

## Current Status: Framework Ready (No Trained Model Bundled)

**No trained machine-learning model is included in this repository.** The ESP32-CAM firmware compiles cleanly out of the box and honestly reports:

```text
inference_status = UNAVAIL
label            = UNK
confidence       = 0
```

Because no model is bundled:
- No accuracy, precision, recall, F1 score, or inference latency benchmarks are claimed.
- The Arduino safety decision engine treats `UNAVAIL` as **degraded/fail-safe** (`DEGRADED` state with door restricted during safe-range readings, escalating immediately to `WARNING` or `DANGER` on ultrasonic proximity).
- Simulated camera detections in `tests/` are strictly software unit tests and simulations, not model evaluations.

## Contents

- [inference_integration.md](inference_integration.md) — Exact step-by-step instructions to export an Edge Impulse Arduino library and activate real inference in `firmware/esp32_camera/`.
- [model_requirements.md](model_requirements.md) — Dataset, class label, input resolution, latency, and validation requirements for training a credible vehicle-versus-no-vehicle model.

## Why Edge Impulse?

Edge Impulse provides a free tier for individual projects, exports self-contained C++/Arduino libraries (quantized `int8` TensorFlow Lite for Microcontrollers), runs entirely offline on the ESP32-CAM without cloud API calls or subscriptions, and exposes a clean `signal_t` + `run_classifier()` API that matches `firmware/esp32_camera/src/vehicle_detection.cpp`.

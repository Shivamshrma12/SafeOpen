# Edge Impulse Model Integration Guide

The ESP32-CAM firmware already includes a compile-time Edge Impulse inference adapter in `firmware/esp32_camera/src/vehicle_detection.cpp`. Follow these exact steps once you have trained a model in Edge Impulse.

## Step 1: Export from Edge Impulse Studio

1. Open your trained Edge Impulse project (`vehicle` vs. `no_vehicle` image classification or FOMO object detection).
2. Navigate to **Deployment**.
3. Select **Arduino library**.
4. Choose **Quantized (int8)** optimization for lowest RAM/Flash usage and fastest ESP32 execution.
5. Click **Build** and download the generated `.zip` archive (for example, `ei-safeopen-vehicle-detection-arduino-1.0.x.zip`).

## Step 2: Install the Library into PlatformIO

Extract the ZIP archive so the library folder lives inside:

```text
firmware/esp32_camera/lib/safeopen_vehicle_detection_inferencing/
```

Confirm the header file name inside `src/`:

```text
firmware/esp32_camera/lib/safeopen_vehicle_detection_inferencing/src/<model_name>_inferencing.h
```

## Step 3: Enable the Inference Build Flag

Open `firmware/esp32_camera/platformio.ini` and uncomment `-DSAFEOPEN_USE_EDGE_IMPULSE`:

```ini
build_flags =
    -DBOARD_HAS_PSRAM
    -mfix-esp32-psram-cache-issue
    -DSAFEOPEN_USE_EDGE_IMPULSE
```

If your exported header name is **not** `safeopen_vehicle_detection_inferencing.h`, also add a matching override flag:

```ini
    -DSAFEOPEN_EI_MODEL_HEADER=\"your_project_name_inferencing.h\"
```

*(If building from the root `platformio.ini`, apply the same flag(s) under `[env:esp32cam]`.)*

## Step 4: Verify Label Names

In `firmware/esp32_camera/include/config.h`, confirm the class strings match your Edge Impulse dataset labels exactly (case-sensitive):

```cpp
constexpr const char* LABEL_VEHICLE_NAME    = "vehicle";
constexpr const char* LABEL_NO_VEHICLE_NAME = "no_vehicle";
```

## Step 5: Compile, Flash, and Verify

```bash
cd firmware/esp32_camera
pio run -t upload -t monitor
```

Expected serial boot messages once integrated:

```text
[CAM] Initialized (QVGA 320x240, PSRAM)
[AI] Edge Impulse model loaded (96x96, labels=2)
[INIT] Camera=OK | AI=LOADED | UART2 TX=14 RX=13 @ 19200 baud
[TX] cam=OK inf=OK lbl=NONE conf=912 t_ms=185
```

*(Values above illustrate message format only; actual timing and confidence depend on your trained model and lighting conditions.)*

## How the Adapter Works Internally

When `SAFEOPEN_USE_EDGE_IMPULSE` is defined, `VehicleDetector::classify()`:

1. Validates that the frame buffer is non-null and formatted as `PIXFORMAT_RGB565`.
2. Registers `eiGetDataFromRgb565()` as the `signal_t::get_data` callback, performing on-the-fly nearest-neighbor resizing and big-endian `RGB565` → packed `0x00RRGGBB` conversion without allocating a full-resolution `RGB888` copy.
3. Calls `run_classifier(&signal, &eiResult, false)`.
4. Supports both standard **image classification** and **FOMO object detection** (`EI_CLASSIFIER_OBJECT_DETECTION == 1`) automatically.
5. Extracts `vehicle` / `no_vehicle` scores, compares against `CONFIDENCE_THRESHOLD` (`0.65f`), and packs confidence as `confidenceX1000` for UART transmission.
6. If `run_classifier()` returns an error, reports `DetInferenceStatus::ERROR` so the Arduino fails safe instead of unlocking blindly.

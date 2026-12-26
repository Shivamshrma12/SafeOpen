# Model Requirements & Dataset Guidelines

This specification defines what a future trained vision model must satisfy before integrating with SAFEOPEN's ESP32-CAM firmware.

## Target Task

Binary classification (or object detection with a `vehicle` class):

| Class Label | UART Token | Description |
|---|---|---|
| `vehicle` | `VEH` | Approaching or adjacent cars, motorcycles, scooters, buses, trucks, auto-rickshaws, and bicycles (road users) |
| `no_vehicle` | `NONE` | Empty road, sidewalk, static parked background, trees, walls, poles |

## Hardware Resource Constraints (AI-Thinker ESP32-CAM)

| Resource | Recommended Budget | Reason |
|---|---|---|
| Model quantization | `int8` | Minimizes RAM and speeds up ESP32 Xtensa LX6 kernels |
| Input resolution | `96×96` RGB | Good balance of detail and inference latency (e.g., MobileNetV1/V2 `0.25`/`0.35` or FOMO) |
| Peak Tensor Arena RAM | `< 350 KB` | Leaves headroom for camera DMA and driver heap |
| Flash size | `< 1.5 MB` | Fits inside `huge_app.csv` partition alongside camera driver |
| Target inference time | `< 300–500 ms` per frame | Keeps end-to-end vision update latency reasonable alongside fast `60 ms` ultrasonic polling |

## Dataset Recommendations

For a credible bench-scale or outdoor prototype evaluation:

- **Quantity:** Aim for a balanced dataset (at least several hundred varied images per class for prototype proof-of-concept; thousands for robust field generalization).
- **Camera Mount Consistency:** Capture images from the same side-view angle and height as the intended door-mounted sensor (including toy/model vehicles if evaluating strictly on a tabletop rig).
- **Diversity:** Include varying lighting (bright sun, shade, overcast, indoor fluorescent, dusk), backgrounds, approach angles, and negative distractors (pedestrians, static walls, moving shadows).
- **Train/Validation/Test Split:** Keep frames captured in different sessions strictly separated between training and test splits to avoid inflated metrics from near-duplicate video frames.

## Evaluation Before Deployment

Measure and document honestly:
- Confusion matrix and false-negative rate on the `vehicle` class (missing an approaching vehicle is far riskier than a false alarm).
- On-device `t_ms` latency printed by `firmware/esp32_camera/src/main.cpp`.
- Behavior under backlight/glare and low light.
- Behavior when confidence hovers near `CONFIDENCE_THRESHOLD` (`0.65f`).

Remember: even a strong classifier on a small `OV2640` sensor cannot replace automotive-grade radar/perception. The Arduino safety engine always lets ultrasonic proximity override vision to `DANGER` whenever an object enters `dangerDistanceCm`.

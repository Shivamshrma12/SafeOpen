#ifndef SAFEOPEN_VEHICLE_DETECTION_H
#define SAFEOPEN_VEHICLE_DETECTION_H

#include <stdint.h>
#include "esp_camera.h"

namespace safeopen {

enum class DetInferenceStatus : uint8_t {
    UNAVAILABLE = 0,  // No trained Edge Impulse model compiled into firmware
    OK,               // Model executed successfully
    ERROR             // Frame invalid or classifier returned an error
};

enum class DetLabel : uint8_t {
    UNKNOWN = 0,
    NO_VEHICLE,
    VEHICLE
};

struct DetectionResult {
    DetInferenceStatus status;
    DetLabel           label;
    float              confidence;       // [0.0 .. 1.0]
    uint16_t           confidenceX1000;  // [0 .. 1000]
    uint32_t           inferenceTimeMs;  // 0 when inference unavailable
};

class VehicleDetector {
public:
    VehicleDetector();

    // Returns true if a compiled inference model is active and ready.
    bool begin();

    bool isModelAvailable() const { return modelAvailable_; }

    // Run vehicle vs. no-vehicle classification on the supplied RGB565 frame.
    // Never fabricates predictions: when no model is compiled in, returns
    // status=UNAVAILABLE, label=UNKNOWN, confidence=0.0f.
    DetectionResult classify(const camera_fb_t* fb);

    static const char* inferenceStatusToken(DetInferenceStatus s);
    static const char* labelToken(DetLabel l);

private:
    bool modelAvailable_;
};

}  // namespace safeopen

#endif  // SAFEOPEN_VEHICLE_DETECTION_H

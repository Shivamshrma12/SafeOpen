#ifndef SAFEOPEN_DISPLAY_H
#define SAFEOPEN_DISPLAY_H

#include <stdint.h>
#include "safety_logic.h"

namespace safeopen {

struct DisplayContext {
    SafetyDecision decision;
    bool           ultrasonicValid;
    float          distanceCm;
    CameraStatus   cameraStatus;
    InferenceStatus inferenceStatus;
    VisionLabel    visionLabel;
    uint16_t       confidenceX1000;
    uint8_t        servoAngleDeg;
};

class StatusDisplay {
public:
    StatusDisplay();

    // Returns true if SSD1306 initialized successfully; false otherwise.
    // On failure, the rest of the safety system continues running normally.
    bool begin();

    bool isAvailable() const { return available_; }

    // Non-blocking refresh (updates immediately on state change or at interval).
    void update(uint32_t nowMs, const DisplayContext& ctx);

private:
    bool        available_;
    uint32_t    lastRefreshMs_;
    SafetyState lastState_;
    ReasonCode  lastReason_;

    void render(const DisplayContext& ctx);
};

}  // namespace safeopen

#endif  // SAFEOPEN_DISPLAY_H

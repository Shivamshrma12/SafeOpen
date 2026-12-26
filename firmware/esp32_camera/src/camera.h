#ifndef SAFEOPEN_CAMERA_H
#define SAFEOPEN_CAMERA_H

#include <stdint.h>
#include "esp_camera.h"

namespace safeopen {

enum class CamState : uint8_t {
    INIT = 0,
    READY,
    ERROR
};

class CameraModule {
public:
    CameraModule();

    // Initialize the OV2640 sensor using pin assignments from include/config.h.
    // Returns true on success. On failure, records error state cleanly.
    bool begin();

    // Deinitialize and attempt recovery when repeated capture failures occur.
    bool reinitialize(uint32_t nowMs);

    // Capture a frame buffer. Caller MUST invoke releaseFrame(fb) after use.
    camera_fb_t* captureFrame();

    // Safely return frame buffer to the driver pool.
    void releaseFrame(camera_fb_t* fb);

    CamState state() const { return state_; }
    uint8_t  captureFailStreak() const { return captureFailStreak_; }
    bool     psramAvailable() const { return psramAvailable_; }

    // String token matching the UART protocol ("INIT", "OK", "ERR").
    const char* statusToken() const;

private:
    CamState state_;
    bool     psramAvailable_;
    uint8_t  captureFailStreak_;
    uint32_t lastInitAttemptMs_;
};

}  // namespace safeopen

#endif  // SAFEOPEN_CAMERA_H

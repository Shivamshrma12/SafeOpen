#ifndef SAFEOPEN_COMM_LINK_H
#define SAFEOPEN_COMM_LINK_H

#include <stdint.h>
#include "safety_logic.h"

namespace safeopen {

// Parsed vision telemetry from the ESP32-CAM UART link.
struct VisionTelemetry {
    bool            hasReceivedFrame;
    uint32_t        lastValidFrameMs;
    uint32_t        lastSequence;
    CameraStatus    cameraStatus;
    InferenceStatus inferenceStatus;
    VisionLabel     label;
    uint16_t        confidenceX1000;   // 0..1000
    uint32_t        remoteUptimeMs;
    uint32_t        validFrames;
    uint32_t        checksumErrors;
    uint32_t        parseErrors;
};

// Pure protocol parser with zero dynamic allocation and zero Arduino dependency.
// Frame format:
//   $SO,<type>,<seq>,<cam_status>,<inf_status>,<label>,<conf_x1000>,<uptime_ms>*<XX>\n
// Example:
//   $SO,DET,42,OK,OK,VEH,872,15420*3A\n
class CommProtocolParser {
public:
    CommProtocolParser();

    void reset();

    // Feed a single received byte; returns true if a complete valid frame was parsed.
    bool feedByte(char ch, uint32_t nowMs);

    const VisionTelemetry& telemetry() const { return telemetry_; }

    // Exposed static helper for unit testing and frame construction.
    static uint8_t computeXorChecksum(const char* payload, uint16_t length);

private:
    static constexpr uint8_t MAX_LINE_LEN = 96;

    char            lineBuf_[MAX_LINE_LEN];
    uint8_t         lineLen_;
    bool            inFrame_;
    VisionTelemetry telemetry_;

    bool parseCompleteLine(uint32_t nowMs);
};

}  // namespace safeopen

#endif  // SAFEOPEN_COMM_LINK_H

#ifndef SAFEOPEN_COMM_TX_H
#define SAFEOPEN_COMM_TX_H

#include <stdint.h>
#include <HardwareSerial.h>
#include "vehicle_detection.h"

namespace safeopen {

class TelemetryTransmitter {
public:
    explicit TelemetryTransmitter(HardwareSerial& port);

    void begin(uint32_t baud, int8_t rxPin, int8_t txPin);

    // Emit a detection frame:
    //   $SO,DET,<seq>,<cam_status>,<inf_status>,<label>,<conf_x1000>,<uptime_ms>*<XX>\n
    void sendDetection(const char* camStatus,
                       const DetectionResult& det,
                       uint32_t uptimeMs);

    // Emit a periodic heartbeat frame:
    //   $SO,HB,<seq>,<cam_status>,<inf_status>,<label>,<conf_x1000>,<uptime_ms>*<XX>\n
    void sendHeartbeat(const char* camStatus,
                       const DetectionResult& lastDet,
                       uint32_t uptimeMs);

    // Drain any incoming bytes from Arduino and return true if a valid PING arrived.
    bool pollForPing();

    static uint8_t computeXorChecksum(const char* payload, uint16_t len);

private:
    HardwareSerial& port_;
    uint32_t        sequence_;
    char            rxBuf_[64];
    uint8_t         rxLen_;
    bool            inFrame_;

    void sendFrame(const char* typeToken,
                   const char* camStatus,
                   const DetectionResult& det,
                   uint32_t uptimeMs);
};

}  // namespace safeopen

#endif  // SAFEOPEN_COMM_TX_H

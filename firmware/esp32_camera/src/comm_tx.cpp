#include "comm_tx.h"

#include <stdio.h>
#include <stdlib.h>
#include <string.h>

namespace safeopen {

TelemetryTransmitter::TelemetryTransmitter(HardwareSerial& port)
    : port_(port),
      sequence_(0),
      rxBuf_{},
      rxLen_(0),
      inFrame_(false) {}

void TelemetryTransmitter::begin(uint32_t baud, int8_t rxPin, int8_t txPin) {
    port_.begin(baud, SERIAL_8N1, rxPin, txPin);
}

uint8_t TelemetryTransmitter::computeXorChecksum(const char* payload, uint16_t len) {
    uint8_t crc = 0;
    for (uint16_t i = 0; i < len; ++i) {
        crc ^= static_cast<uint8_t>(payload[i]);
    }
    return crc;
}

void TelemetryTransmitter::sendFrame(const char* typeToken,
                                     const char* camStatus,
                                     const DetectionResult& det,
                                     uint32_t uptimeMs) {
    char payload[80];
    ++sequence_;

    snprintf(payload,
             sizeof(payload),
             "SO,%s,%lu,%s,%s,%s,%u,%lu",
             typeToken,
             static_cast<unsigned long>(sequence_),
             camStatus,
             VehicleDetector::inferenceStatusToken(det.status),
             VehicleDetector::labelToken(det.label),
             static_cast<unsigned>(det.confidenceX1000),
             static_cast<unsigned long>(uptimeMs));

    const uint8_t crc = computeXorChecksum(payload, static_cast<uint16_t>(strlen(payload)));

    port_.print('$');
    port_.print(payload);
    port_.print('*');
    if (crc < 0x10) {
        port_.print('0');
    }
    port_.print(crc, HEX);
    port_.print('\n');
}

void TelemetryTransmitter::sendDetection(const char* camStatus,
                                         const DetectionResult& det,
                                         uint32_t uptimeMs) {
    sendFrame("DET", camStatus, det, uptimeMs);
}

void TelemetryTransmitter::sendHeartbeat(const char* camStatus,
                                         const DetectionResult& lastDet,
                                         uint32_t uptimeMs) {
    sendFrame("HB", camStatus, lastDet, uptimeMs);
}

bool TelemetryTransmitter::pollForPing() {
    bool pingSeen = false;

    while (port_.available() > 0) {
        const char ch = static_cast<char>(port_.read());
        if (ch == '$') {
            inFrame_ = true;
            rxLen_   = 0;
            continue;
        }
        if (!inFrame_) {
            continue;
        }
        if (ch == '\r') {
            continue;
        }
        if (ch == '\n') {
            rxBuf_[rxLen_] = '\0';
            inFrame_ = false;
            rxLen_   = 0;

            char* star = strchr(rxBuf_, '*');
            if (star != nullptr && strlen(star + 1) == 2) {
                const uint16_t pLen = static_cast<uint16_t>(star - rxBuf_);
                const uint8_t expected = static_cast<uint8_t>(strtoul(star + 1, nullptr, 16));
                if (computeXorChecksum(rxBuf_, pLen) == expected) {
                    *star = '\0';
                    if (strstr(rxBuf_, "SO,CMD,") == rxBuf_ && strstr(rxBuf_, ",PING") != nullptr) {
                        pingSeen = true;
                    }
                }
            }
            continue;
        }

        if (rxLen_ < (sizeof(rxBuf_) - 1)) {
            rxBuf_[rxLen_++] = ch;
        } else {
            inFrame_ = false;
            rxLen_   = 0;
        }
    }

    return pingSeen;
}

}  // namespace safeopen

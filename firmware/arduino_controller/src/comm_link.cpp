#include "comm_link.h"

#include <stdlib.h>
#include <string.h>

namespace safeopen {

namespace {

int8_t hexCharToVal(char c) {
    if (c >= '0' && c <= '9') return static_cast<int8_t>(c - '0');
    if (c >= 'A' && c <= 'F') return static_cast<int8_t>(10 + (c - 'A'));
    if (c >= 'a' && c <= 'f') return static_cast<int8_t>(10 + (c - 'a'));
    return -1;
}

CameraStatus parseCameraStatus(const char* tok) {
    if (strcmp(tok, "OK") == 0)   return CameraStatus::OK;
    if (strcmp(tok, "INIT") == 0) return CameraStatus::INIT;
    return CameraStatus::ERROR;
}

InferenceStatus parseInferenceStatus(const char* tok) {
    if (strcmp(tok, "OK") == 0)      return InferenceStatus::OK;
    if (strcmp(tok, "ERR") == 0)     return InferenceStatus::ERROR;
    return InferenceStatus::UNAVAILABLE;
}

VisionLabel parseVisionLabel(const char* tok) {
    if (strcmp(tok, "VEH") == 0)  return VisionLabel::VEHICLE;
    if (strcmp(tok, "NONE") == 0) return VisionLabel::NO_VEHICLE;
    return VisionLabel::UNKNOWN;
}

bool parseUint32Strict(const char* tok, uint32_t& out) {
    if (tok == nullptr || tok[0] == '\0') {
        return false;
    }
    char* endPtr = nullptr;
    const unsigned long val = strtoul(tok, &endPtr, 10);
    if (endPtr == tok || *endPtr != '\0') {
        return false;
    }
    out = static_cast<uint32_t>(val);
    return true;
}

}  // namespace

CommProtocolParser::CommProtocolParser()
    : lineBuf_{},
      lineLen_(0),
      inFrame_(false),
      telemetry_{false, 0, 0, CameraStatus::INIT, InferenceStatus::UNAVAILABLE,
                 VisionLabel::UNKNOWN, 0, 0, 0, 0, 0} {}

void CommProtocolParser::reset() {
    lineLen_ = 0;
    inFrame_ = false;
    telemetry_ = VisionTelemetry{
        false, 0, 0, CameraStatus::INIT, InferenceStatus::UNAVAILABLE,
        VisionLabel::UNKNOWN, 0, 0, 0, 0, 0
    };
}

uint8_t CommProtocolParser::computeXorChecksum(const char* payload, uint16_t length) {
    uint8_t crc = 0;
    for (uint16_t i = 0; i < length; ++i) {
        crc ^= static_cast<uint8_t>(payload[i]);
    }
    return crc;
}

bool CommProtocolParser::feedByte(char ch, uint32_t nowMs) {
    if (ch == '$') {
        inFrame_ = true;
        lineLen_ = 0;
        return false;
    }

    if (!inFrame_) {
        return false;
    }

    if (ch == '\r') {
        return false;
    }

    if (ch == '\n') {
        lineBuf_[lineLen_] = '\0';
        inFrame_ = false;
        const bool ok = parseCompleteLine(nowMs);
        lineLen_ = 0;
        return ok;
    }

    if (lineLen_ >= (MAX_LINE_LEN - 1)) {
        // Frame overflow - discard safely
        inFrame_ = false;
        lineLen_ = 0;
        ++telemetry_.parseErrors;
        return false;
    }

    lineBuf_[lineLen_++] = ch;
    return false;
}

bool CommProtocolParser::parseCompleteLine(uint32_t nowMs) {
    // Locate checksum delimiter '*'
    char* star = strchr(lineBuf_, '*');
    if (star == nullptr) {
        ++telemetry_.parseErrors;
        return false;
    }

    const uint16_t payloadLen = static_cast<uint16_t>(star - lineBuf_);
    if (strlen(star + 1) != 2) {
        ++telemetry_.checksumErrors;
        return false;
    }

    const int8_t hi = hexCharToVal(star[1]);
    const int8_t lo = hexCharToVal(star[2]);
    if (hi < 0 || lo < 0) {
        ++telemetry_.checksumErrors;
        return false;
    }

    const uint8_t expected = static_cast<uint8_t>((hi << 4) | lo);
    const uint8_t actual   = computeXorChecksum(lineBuf_, payloadLen);
    if (actual != expected) {
        ++telemetry_.checksumErrors;
        return false;
    }

    // Null-terminate payload for safe in-place tokenization
    *star = '\0';

    // Expect 8 comma-separated fields:
    //   0: SO
    //   1: DET or HB
    //   2: seq
    //   3: cam_status
    //   4: inf_status
    //   5: label
    //   6: conf_x1000
    //   7: uptime_ms
    char* fields[8];
    uint8_t count = 0;
    char* cursor = lineBuf_;
    fields[count++] = cursor;

    while (*cursor != '\0' && count < 8) {
        if (*cursor == ',') {
            *cursor = '\0';
            fields[count++] = cursor + 1;
        }
        ++cursor;
    }

    // Reject frames with extra unexpected commas or fewer than 8 fields
    if (count != 8 || strchr(fields[7], ',') != nullptr) {
        ++telemetry_.parseErrors;
        return false;
    }

    if (strcmp(fields[0], "SO") != 0) {
        ++telemetry_.parseErrors;
        return false;
    }

    if (strcmp(fields[1], "DET") != 0 && strcmp(fields[1], "HB") != 0) {
        ++telemetry_.parseErrors;
        return false;
    }

    uint32_t seq = 0;
    uint32_t conf = 0;
    uint32_t uptime = 0;
    if (!parseUint32Strict(fields[2], seq) ||
        !parseUint32Strict(fields[6], conf) ||
        !parseUint32Strict(fields[7], uptime)) {
        ++telemetry_.parseErrors;
        return false;
    }

    if (conf > 1000UL) {
        conf = 1000UL;
    }

    telemetry_.hasReceivedFrame = true;
    telemetry_.lastValidFrameMs = nowMs;
    telemetry_.lastSequence     = seq;
    telemetry_.cameraStatus     = parseCameraStatus(fields[3]);
    telemetry_.inferenceStatus  = parseInferenceStatus(fields[4]);
    telemetry_.label            = parseVisionLabel(fields[5]);
    telemetry_.confidenceX1000  = static_cast<uint16_t>(conf);
    telemetry_.remoteUptimeMs   = uptime;
    ++telemetry_.validFrames;
    return true;
}

}  // namespace safeopen

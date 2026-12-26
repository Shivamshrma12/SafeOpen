#ifndef SAFEOPEN_SAFETY_LOGIC_H
#define SAFEOPEN_SAFETY_LOGIC_H

#include <stdint.h>

// ============================================================================
// SAFEOPEN - Hardware-Independent Safety Decision Engine
//
// This module contains NO Arduino.h dependency so it can be compiled both on
// ATmega328P (Arduino Uno) and on host machines for automated unit testing.
// ============================================================================

namespace safeopen {

enum class SafetyState : uint8_t {
    INIT = 0,          // Startup self-check; door remains restricted
    SAFE,              // No immediate traffic threat; door unlocked
    CAUTION_DEGRADED,  // Sensor/vision/link fault; fail-safe door restriction
    WARNING,           // Potential approaching threat or vision-only detection
    DANGER             // Immediate threat inside danger threshold; door locked
};

enum class LockCommand : uint8_t {
    UNLOCKED = 0,
    LOCKED_RESTRICTED
};

enum class CameraStatus : uint8_t {
    INIT = 0,
    OK,
    ERROR
};

enum class InferenceStatus : uint8_t {
    UNAVAILABLE = 0,   // Trained model not loaded / inference bypassed
    OK,
    ERROR
};

enum class VisionLabel : uint8_t {
    UNKNOWN = 0,
    NO_VEHICLE,
    VEHICLE
};

enum class ReasonCode : uint8_t {
    STARTUP_SELF_CHECK = 0,
    CLEAR,
    PROXIMITY_DANGER,
    FUSED_VEHICLE_DANGER,
    DANGER_HOLD_ACTIVE,
    PROXIMITY_WARNING,
    VISION_VEHICLE_WARNING,
    APPROACHING_OBJECT,
    ULTRASONIC_FAULT,
    COMM_TIMEOUT,
    CAMERA_FAULT,
    INFERENCE_UNAVAILABLE,
    INFERENCE_ERROR,
    RECOVERY_DEBOUNCE
};

struct SafetyConfig {
    float    dangerDistanceCm;
    float    warningDistanceCm;
    float    safeClearHysteresisCm;
    float    approachSpeedWarnCmPerS;
    float    approachZoneMarginCm;
    float    visionConfidenceThreshold;
    uint32_t startupWarmupMs;
    uint32_t dangerHoldMs;
    uint32_t warningToSafeDebounceMs;
    uint32_t commTimeoutMs;
    uint8_t  maxInvalidUltrasonicStreak;
    bool     degradedRestrictDoor;
};

struct SensorSnapshot {
    uint32_t nowMs;

    // Ultrasonic distance sensing
    bool     ultrasonicValid;
    float    distanceCm;
    float    approachSpeedCmPerS;   // Positive = object moving closer
    uint8_t  invalidUltrasonicStreak;

    // Vision telemetry (from ESP32-CAM)
    bool            commFrameReceived;
    uint32_t        lastCommFrameMs;
    CameraStatus    cameraStatus;
    InferenceStatus inferenceStatus;
    VisionLabel     visionLabel;
    float           visionConfidence;  // Normalized [0.0 .. 1.0]
};

struct SafetyDecision {
    SafetyState state;
    LockCommand lockCommand;
    ReasonCode  reason;
    bool        stateChanged;
    bool        visionHealthy;
    bool        commTimedOut;
    bool        ultrasonicFault;
    uint32_t    stateEnteredMs;
    uint32_t    dangerHoldRemainingMs;
};

// Return default prototype safety thresholds matching include/config.h.
SafetyConfig defaultSafetyConfig();

// Human-readable labels for Serial debug logs, OLED display, and tests.
const char* safetyStateToString(SafetyState state);
const char* reasonCodeToString(ReasonCode reason);
const char* visionLabelToString(VisionLabel label);
const char* cameraStatusToString(CameraStatus status);
const char* inferenceStatusToString(InferenceStatus status);

class SafetyEngine {
public:
    SafetyEngine();
    explicit SafetyEngine(const SafetyConfig& config);

    void reset(uint32_t nowMs = 0);
    void setConfig(const SafetyConfig& config);
    const SafetyConfig& config() const { return cfg_; }

    SafetyState currentState() const { return state_; }
    LockCommand currentLockCommand() const { return lockCommand_; }

    // Evaluate a single snapshot and update the internal state machine.
    SafetyDecision evaluate(const SensorSnapshot& snapshot);

private:
    SafetyConfig cfg_;
    SafetyState  state_;
    LockCommand  lockCommand_;
    ReasonCode   lastReason_;
    uint32_t     bootMs_;
    uint32_t     stateEnteredMs_;
    uint32_t     dangerHoldUntilMs_;
    uint32_t     clearCandidateSinceMs_;
    bool         hasClearCandidate_;

    static bool hasElapsed(uint32_t nowMs, uint32_t startMs, uint32_t durationMs);
    static bool isBeforeDeadline(uint32_t nowMs, uint32_t deadlineMs);
    LockCommand lockForState(SafetyState target) const;
};

}  // namespace safeopen

#endif  // SAFEOPEN_SAFETY_LOGIC_H

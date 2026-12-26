#include "safety_logic.h"

namespace safeopen {

SafetyConfig defaultSafetyConfig() {
    SafetyConfig cfg{};
    cfg.dangerDistanceCm           = 80.0f;
    cfg.warningDistanceCm          = 180.0f;
    cfg.safeClearHysteresisCm      = 20.0f;
    cfg.approachSpeedWarnCmPerS    = 20.0f;
    cfg.approachZoneMarginCm       = 60.0f;
    cfg.visionConfidenceThreshold  = 0.65f;
    cfg.startupWarmupMs            = 500UL;
    cfg.dangerHoldMs               = 2000UL;
    cfg.warningToSafeDebounceMs    = 800UL;
    cfg.commTimeoutMs              = 2500UL;
    cfg.maxInvalidUltrasonicStreak = 3;
    cfg.degradedRestrictDoor       = true;
    return cfg;
}

const char* safetyStateToString(SafetyState state) {
    switch (state) {
        case SafetyState::INIT:             return "INIT";
        case SafetyState::SAFE:             return "SAFE";
        case SafetyState::CAUTION_DEGRADED: return "DEGRADED";
        case SafetyState::WARNING:          return "WARNING";
        case SafetyState::DANGER:           return "DANGER";
        default:                            return "UNKNOWN";
    }
}

const char* reasonCodeToString(ReasonCode reason) {
    switch (reason) {
        case ReasonCode::STARTUP_SELF_CHECK:     return "STARTUP_CHECK";
        case ReasonCode::CLEAR:                  return "CLEAR";
        case ReasonCode::PROXIMITY_DANGER:       return "PROXIMITY_DANGER";
        case ReasonCode::FUSED_VEHICLE_DANGER:   return "FUSED_VEH_DANGER";
        case ReasonCode::DANGER_HOLD_ACTIVE:     return "DANGER_HOLD";
        case ReasonCode::PROXIMITY_WARNING:      return "PROXIMITY_WARN";
        case ReasonCode::VISION_VEHICLE_WARNING: return "VISION_VEH_WARN";
        case ReasonCode::APPROACHING_OBJECT:     return "APPROACHING";
        case ReasonCode::ULTRASONIC_FAULT:       return "US_FAULT";
        case ReasonCode::COMM_TIMEOUT:           return "COMM_TIMEOUT";
        case ReasonCode::CAMERA_FAULT:           return "CAM_FAULT";
        case ReasonCode::INFERENCE_UNAVAILABLE:  return "INF_UNAVAIL";
        case ReasonCode::INFERENCE_ERROR:        return "INF_ERROR";
        case ReasonCode::RECOVERY_DEBOUNCE:      return "RECOVERING";
        default:                                 return "UNKNOWN";
    }
}

const char* visionLabelToString(VisionLabel label) {
    switch (label) {
        case VisionLabel::NO_VEHICLE: return "NONE";
        case VisionLabel::VEHICLE:    return "VEH";
        case VisionLabel::UNKNOWN:
        default:                      return "UNK";
    }
}

const char* cameraStatusToString(CameraStatus status) {
    switch (status) {
        case CameraStatus::INIT:  return "INIT";
        case CameraStatus::OK:    return "OK";
        case CameraStatus::ERROR: return "ERR";
        default:                  return "UNK";
    }
}

const char* inferenceStatusToString(InferenceStatus status) {
    switch (status) {
        case InferenceStatus::OK:          return "OK";
        case InferenceStatus::ERROR:       return "ERR";
        case InferenceStatus::UNAVAILABLE:
        default:                           return "UNAVAIL";
    }
}

SafetyEngine::SafetyEngine()
    : cfg_(defaultSafetyConfig()),
      state_(SafetyState::INIT),
      lockCommand_(LockCommand::LOCKED_RESTRICTED),
      lastReason_(ReasonCode::STARTUP_SELF_CHECK),
      bootMs_(0),
      stateEnteredMs_(0),
      dangerHoldUntilMs_(0),
      clearCandidateSinceMs_(0),
      hasClearCandidate_(false) {}

SafetyEngine::SafetyEngine(const SafetyConfig& config)
    : cfg_(config),
      state_(SafetyState::INIT),
      lockCommand_(LockCommand::LOCKED_RESTRICTED),
      lastReason_(ReasonCode::STARTUP_SELF_CHECK),
      bootMs_(0),
      stateEnteredMs_(0),
      dangerHoldUntilMs_(0),
      clearCandidateSinceMs_(0),
      hasClearCandidate_(false) {}

void SafetyEngine::reset(uint32_t nowMs) {
    state_                 = SafetyState::INIT;
    lockCommand_           = LockCommand::LOCKED_RESTRICTED;
    lastReason_            = ReasonCode::STARTUP_SELF_CHECK;
    bootMs_                = nowMs;
    stateEnteredMs_        = nowMs;
    dangerHoldUntilMs_     = 0;
    clearCandidateSinceMs_ = 0;
    hasClearCandidate_     = false;
}

void SafetyEngine::setConfig(const SafetyConfig& config) {
    cfg_ = config;
}

bool SafetyEngine::hasElapsed(uint32_t nowMs, uint32_t startMs, uint32_t durationMs) {
    // Rollover-safe unsigned subtraction
    return static_cast<uint32_t>(nowMs - startMs) >= durationMs;
}

bool SafetyEngine::isBeforeDeadline(uint32_t nowMs, uint32_t deadlineMs) {
    // Signed difference handles 32-bit millis() wraparound safely
    return static_cast<int32_t>(deadlineMs - nowMs) > 0;
}

LockCommand SafetyEngine::lockForState(SafetyState target) const {
    switch (target) {
        case SafetyState::SAFE:
            return LockCommand::UNLOCKED;
        case SafetyState::CAUTION_DEGRADED:
            return cfg_.degradedRestrictDoor
                       ? LockCommand::LOCKED_RESTRICTED
                       : LockCommand::UNLOCKED;
        case SafetyState::INIT:
        case SafetyState::WARNING:
        case SafetyState::DANGER:
        default:
            return LockCommand::LOCKED_RESTRICTED;
    }
}

SafetyDecision SafetyEngine::evaluate(const SensorSnapshot& s) {
    const SafetyState prevState = state_;

    // ------------------------------------------------------------------------
    // 1. Derive health flags for each sensing subsystem
    // ------------------------------------------------------------------------
    const bool ultrasonicFault =
        (s.invalidUltrasonicStreak >= cfg_.maxInvalidUltrasonicStreak);

    const bool commTimedOut =
        !s.commFrameReceived ||
        hasElapsed(s.nowMs, s.lastCommFrameMs, cfg_.commTimeoutMs);

    const bool visionHealthy =
        !commTimedOut &&
        (s.cameraStatus == CameraStatus::OK) &&
        (s.inferenceStatus == InferenceStatus::OK);

    const bool visionConfidentVehicle =
        visionHealthy &&
        (s.visionLabel == VisionLabel::VEHICLE) &&
        (s.visionConfidence >= cfg_.visionConfidenceThreshold);

    // Effective warning threshold incorporates hysteresis when leaving
    // non-SAFE states to prevent oscillation near the boundary.
    const float clearDistanceCm = cfg_.warningDistanceCm + cfg_.safeClearHysteresisCm;
    const float effectiveWarnThresholdCm =
        (state_ == SafetyState::SAFE) ? cfg_.warningDistanceCm : clearDistanceCm;

    // ------------------------------------------------------------------------
    // 2. Priority-ordered state evaluation
    // ------------------------------------------------------------------------
    SafetyState nextState  = state_;
    ReasonCode  nextReason = lastReason_;

    // Check immediate danger conditions first (always overrides startup/warmup)
    const bool proximityDanger =
        s.ultrasonicValid && (s.distanceCm <= cfg_.dangerDistanceCm);

    const bool fusedVehicleDanger =
        s.ultrasonicValid &&
        (s.distanceCm <= cfg_.warningDistanceCm) &&
        visionConfidentVehicle;

    const bool holdActive = isBeforeDeadline(s.nowMs, dangerHoldUntilMs_);

    if (proximityDanger) {
        nextState          = SafetyState::DANGER;
        nextReason         = ReasonCode::PROXIMITY_DANGER;
        dangerHoldUntilMs_ = s.nowMs + cfg_.dangerHoldMs;
        hasClearCandidate_ = false;
    } else if (fusedVehicleDanger) {
        nextState          = SafetyState::DANGER;
        nextReason         = ReasonCode::FUSED_VEHICLE_DANGER;
        dangerHoldUntilMs_ = s.nowMs + cfg_.dangerHoldMs;
        hasClearCandidate_ = false;
    } else if (holdActive && state_ == SafetyState::DANGER) {
        // Keep the door locked for the full hold window after danger clears
        nextState          = SafetyState::DANGER;
        nextReason         = ReasonCode::DANGER_HOLD_ACTIVE;
        hasClearCandidate_ = false;
    } else if (!hasElapsed(s.nowMs, bootMs_, cfg_.startupWarmupMs) &&
               state_ == SafetyState::INIT) {
        // Stay restricted during startup self-check window
        nextState          = SafetyState::INIT;
        nextReason         = ReasonCode::STARTUP_SELF_CHECK;
        hasClearCandidate_ = false;
    } else {
        // Non-danger warning conditions
        const bool proximityWarning =
            s.ultrasonicValid && (s.distanceCm <= effectiveWarnThresholdCm);

        const bool approachingWarning =
            s.ultrasonicValid &&
            (s.distanceCm <= (cfg_.warningDistanceCm + cfg_.approachZoneMarginCm)) &&
            (s.approachSpeedCmPerS >= cfg_.approachSpeedWarnCmPerS);

        if (proximityWarning) {
            nextState          = SafetyState::WARNING;
            nextReason         = ReasonCode::PROXIMITY_WARNING;
            hasClearCandidate_ = false;
        } else if (visionConfidentVehicle) {
            nextState          = SafetyState::WARNING;
            nextReason         = ReasonCode::VISION_VEHICLE_WARNING;
            hasClearCandidate_ = false;
        } else if (approachingWarning) {
            nextState          = SafetyState::WARNING;
            nextReason         = ReasonCode::APPROACHING_OBJECT;
            hasClearCandidate_ = false;
        } else if (ultrasonicFault || !s.ultrasonicValid) {
            // Do not unlock when primary range sensor is faulted or invalid
            nextState          = SafetyState::CAUTION_DEGRADED;
            nextReason         = ReasonCode::ULTRASONIC_FAULT;
            hasClearCandidate_ = false;
        } else if (commTimedOut) {
            nextState          = SafetyState::CAUTION_DEGRADED;
            nextReason         = ReasonCode::COMM_TIMEOUT;
            hasClearCandidate_ = false;
        } else if (s.cameraStatus != CameraStatus::OK) {
            nextState          = SafetyState::CAUTION_DEGRADED;
            nextReason         = ReasonCode::CAMERA_FAULT;
            hasClearCandidate_ = false;
        } else if (s.inferenceStatus == InferenceStatus::ERROR) {
            nextState          = SafetyState::CAUTION_DEGRADED;
            nextReason         = ReasonCode::INFERENCE_ERROR;
            hasClearCandidate_ = false;
        } else if (s.inferenceStatus != InferenceStatus::OK) {
            nextState          = SafetyState::CAUTION_DEGRADED;
            nextReason         = ReasonCode::INFERENCE_UNAVAILABLE;
            hasClearCandidate_ = false;
        } else {
            // All sensors healthy and no threat detected: apply recovery debounce
            if (state_ == SafetyState::SAFE) {
                nextState          = SafetyState::SAFE;
                nextReason         = ReasonCode::CLEAR;
                hasClearCandidate_ = false;
            } else {
                if (!hasClearCandidate_) {
                    hasClearCandidate_     = true;
                    clearCandidateSinceMs_ = s.nowMs;
                }
                if (hasElapsed(s.nowMs, clearCandidateSinceMs_, cfg_.warningToSafeDebounceMs)) {
                    nextState          = SafetyState::SAFE;
                    nextReason         = ReasonCode::CLEAR;
                    hasClearCandidate_ = false;
                } else {
                    // Hold previous restricted state until debounce finishes
                    nextState  = (state_ == SafetyState::DANGER)
                                     ? SafetyState::WARNING
                                     : state_;
                    nextReason = ReasonCode::RECOVERY_DEBOUNCE;
                }
            }
        }
    }

    // ------------------------------------------------------------------------
    // 3. Commit state transition and compose output decision
    // ------------------------------------------------------------------------
    const bool changed = (nextState != prevState);
    if (changed) {
        state_          = nextState;
        stateEnteredMs_ = s.nowMs;
    }

    lastReason_  = nextReason;
    lockCommand_ = lockForState(state_);

    uint32_t holdRemaining = 0;
    if (isBeforeDeadline(s.nowMs, dangerHoldUntilMs_)) {
        holdRemaining = static_cast<uint32_t>(dangerHoldUntilMs_ - s.nowMs);
    }

    SafetyDecision decision{};
    decision.state                 = state_;
    decision.lockCommand           = lockCommand_;
    decision.reason                = lastReason_;
    decision.stateChanged          = changed;
    decision.visionHealthy         = visionHealthy;
    decision.commTimedOut          = commTimedOut;
    decision.ultrasonicFault       = ultrasonicFault;
    decision.stateEnteredMs        = stateEnteredMs_;
    decision.dangerHoldRemainingMs = holdRemaining;
    return decision;
}

}  // namespace safeopen

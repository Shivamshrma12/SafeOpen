#include "alert.h"

#include <Arduino.h>
#include "config.h"

namespace safeopen {

AlertController::AlertController(uint8_t ledSafePin,
                                 uint8_t ledWarnPin,
                                 uint8_t ledDangerPin,
                                 uint8_t ledLockedPin,
                                 uint8_t buzzerPin)
    : ledSafePin_(ledSafePin),
      ledWarnPin_(ledWarnPin),
      ledDangerPin_(ledDangerPin),
      ledLockedPin_(ledLockedPin),
      buzzerPin_(buzzerPin),
      lastToggleMs_(0),
      blinkPhase_(false),
      lastState_(SafetyState::INIT) {}

void AlertController::begin() {
    pinMode(ledSafePin_, OUTPUT);
    pinMode(ledWarnPin_, OUTPUT);
    pinMode(ledDangerPin_, OUTPUT);
    pinMode(ledLockedPin_, OUTPUT);
    if (cfg::ENABLE_BUZZER) {
        pinMode(buzzerPin_, OUTPUT);
        digitalWrite(buzzerPin_, LOW);
    }
    allOff();
    lastToggleMs_ = millis();
}

void AlertController::allOff() {
    digitalWrite(ledSafePin_, LOW);
    digitalWrite(ledWarnPin_, LOW);
    digitalWrite(ledDangerPin_, LOW);
    digitalWrite(ledLockedPin_, LOW);
    if (cfg::ENABLE_BUZZER) {
        digitalWrite(buzzerPin_, LOW);
    }
}

void AlertController::update(uint32_t nowMs, SafetyState state, LockCommand lockCmd) {
    // Determine blink period for the active safety state
    uint32_t periodMs = 0;
    switch (state) {
        case SafetyState::INIT:             periodMs = cfg::LED_INIT_BLINK_MS;     break;
        case SafetyState::WARNING:          periodMs = cfg::LED_WARN_BLINK_MS;     break;
        case SafetyState::DANGER:           periodMs = cfg::LED_DANGER_BLINK_MS;   break;
        case SafetyState::CAUTION_DEGRADED: periodMs = cfg::LED_DEGRADED_BLINK_MS; break;
        case SafetyState::SAFE:
        default:                            periodMs = 0;                          break;
    }

    if (state != lastState_) {
        lastState_    = state;
        blinkPhase_   = true;
        lastToggleMs_ = nowMs;
    } else if (periodMs > 0 && static_cast<uint32_t>(nowMs - lastToggleMs_) >= periodMs) {
        blinkPhase_   = !blinkPhase_;
        lastToggleMs_ = nowMs;
    }

    bool safeOn   = false;
    bool warnOn   = false;
    bool dangerOn = false;
    bool buzzerOn = false;

    switch (state) {
        case SafetyState::SAFE:
            safeOn = true;
            break;
        case SafetyState::INIT:
            warnOn = blinkPhase_;
            break;
        case SafetyState::WARNING:
            warnOn = blinkPhase_;
            break;
        case SafetyState::DANGER:
            dangerOn = blinkPhase_;
            buzzerOn = blinkPhase_;
            break;
        case SafetyState::CAUTION_DEGRADED:
            warnOn   = blinkPhase_;
            dangerOn = !blinkPhase_;
            break;
    }

    digitalWrite(ledSafePin_, safeOn ? HIGH : LOW);
    digitalWrite(ledWarnPin_, warnOn ? HIGH : LOW);
    digitalWrite(ledDangerPin_, dangerOn ? HIGH : LOW);
    digitalWrite(ledLockedPin_, (lockCmd == LockCommand::LOCKED_RESTRICTED) ? HIGH : LOW);

    if (cfg::ENABLE_BUZZER) {
        digitalWrite(buzzerPin_, buzzerOn ? HIGH : LOW);
    }
}

}  // namespace safeopen

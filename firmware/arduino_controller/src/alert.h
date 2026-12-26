#ifndef SAFEOPEN_ALERT_H
#define SAFEOPEN_ALERT_H

#include <stdint.h>
#include "safety_logic.h"

namespace safeopen {

class AlertController {
public:
    AlertController(uint8_t ledSafePin,
                    uint8_t ledWarnPin,
                    uint8_t ledDangerPin,
                    uint8_t ledLockedPin,
                    uint8_t buzzerPin);

    void begin();

    // Non-blocking indicator update for LEDs and optional piezo buzzer.
    void update(uint32_t nowMs, SafetyState state, LockCommand lockCmd);

    void allOff();

private:
    uint8_t     ledSafePin_;
    uint8_t     ledWarnPin_;
    uint8_t     ledDangerPin_;
    uint8_t     ledLockedPin_;
    uint8_t     buzzerPin_;
    uint32_t    lastToggleMs_;
    bool        blinkPhase_;
    SafetyState lastState_;
};

}  // namespace safeopen

#endif  // SAFEOPEN_ALERT_H

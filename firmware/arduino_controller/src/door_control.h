#ifndef SAFEOPEN_DOOR_CONTROL_H
#define SAFEOPEN_DOOR_CONTROL_H

#include <stdint.h>
#include <Servo.h>
#include "safety_logic.h"

namespace safeopen {

class DoorController {
public:
    explicit DoorController(uint8_t servoPin);

    // Attach servo and move immediately to the safe restricted startup position.
    void begin();

    // Update target angle from safety decision (deduplicates unchanged commands).
    void applyCommand(LockCommand command);

    // Non-blocking smooth slew update; call frequently from loop().
    void update(uint32_t nowMs);

    uint8_t     currentAngleDeg() const { return currentAngleDeg_; }
    uint8_t     targetAngleDeg() const { return targetAngleDeg_; }
    LockCommand lastCommand() const { return lastCommand_; }
    bool        isMoving() const { return currentAngleDeg_ != targetAngleDeg_; }

private:
    uint8_t     servoPin_;
    Servo       servo_;
    bool        attached_;
    uint8_t     currentAngleDeg_;
    uint8_t     targetAngleDeg_;
    LockCommand lastCommand_;
    uint32_t    lastStepMs_;

    void ensureAttached();
    void writeAngle(uint8_t angleDeg);
};

}  // namespace safeopen

#endif  // SAFEOPEN_DOOR_CONTROL_H

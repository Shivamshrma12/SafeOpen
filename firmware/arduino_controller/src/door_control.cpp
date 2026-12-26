#include "door_control.h"

#include <Arduino.h>
#include "config.h"

namespace safeopen {

DoorController::DoorController(uint8_t servoPin)
    : servoPin_(servoPin),
      attached_(false),
      currentAngleDeg_(cfg::SERVO_ANGLE_RESTRICTED_DEG),
      targetAngleDeg_(cfg::SERVO_ANGLE_RESTRICTED_DEG),
      lastCommand_(LockCommand::LOCKED_RESTRICTED),
      lastStepMs_(0) {}

void DoorController::ensureAttached() {
    if (!attached_) {
        servo_.attach(servoPin_);
        attached_ = true;
    }
}

void DoorController::writeAngle(uint8_t angleDeg) {
    ensureAttached();
    servo_.write(angleDeg);
    currentAngleDeg_ = angleDeg;
}

void DoorController::begin() {
    // Fail-safe startup: place the mechanism in the restricted position first
    targetAngleDeg_ = cfg::SERVO_ANGLE_RESTRICTED_DEG;
    lastCommand_    = LockCommand::LOCKED_RESTRICTED;
    writeAngle(cfg::SERVO_ANGLE_RESTRICTED_DEG);
    lastStepMs_ = millis();
}

void DoorController::applyCommand(LockCommand command) {
    // Deduplicate identical commands to prevent unnecessary servo chatter
    if (command == lastCommand_) {
        return;
    }
    lastCommand_ = command;

    if (command == LockCommand::LOCKED_RESTRICTED) {
        targetAngleDeg_ = cfg::SERVO_ANGLE_RESTRICTED_DEG;
    } else {
        targetAngleDeg_ = cfg::SERVO_ANGLE_UNLOCKED_DEG;
    }
}

void DoorController::update(uint32_t nowMs) {
    if (currentAngleDeg_ == targetAngleDeg_) {
        if (cfg::SERVO_DETACH_WHEN_IDLE && attached_) {
            servo_.detach();
            attached_ = false;
        }
        return;
    }

    if (static_cast<uint32_t>(nowMs - lastStepMs_) < cfg::SERVO_STEP_INTERVAL_MS) {
        return;
    }
    lastStepMs_ = nowMs;

    const uint8_t step = (cfg::SERVO_STEP_DEG == 0) ? 1 : cfg::SERVO_STEP_DEG;
    uint8_t nextAngle = currentAngleDeg_;

    if (currentAngleDeg_ < targetAngleDeg_) {
        const uint8_t diff = static_cast<uint8_t>(targetAngleDeg_ - currentAngleDeg_);
        nextAngle = (diff > step) ? static_cast<uint8_t>(currentAngleDeg_ + step) : targetAngleDeg_;
    } else {
        const uint8_t diff = static_cast<uint8_t>(currentAngleDeg_ - targetAngleDeg_);
        nextAngle = (diff > step) ? static_cast<uint8_t>(currentAngleDeg_ - step) : targetAngleDeg_;
    }

    writeAngle(nextAngle);
}

}  // namespace safeopen

#include "display.h"

#include <Arduino.h>
#include <Wire.h>
#include "SSD1306Ascii.h"
#include "SSD1306AsciiWire.h"
#include "config.h"

namespace safeopen {

namespace {

// Zero-framebuffer SSD1306 I2C driver (uses no 1024-byte heap allocation,
// keeping ATmega328P SRAM headroom safe alongside Servo + SoftwareSerial).
SSD1306AsciiWire g_oled;

bool probeI2cDevice(uint8_t address) {
    Wire.beginTransmission(address);
    return Wire.endTransmission() == 0;
}

}  // namespace

StatusDisplay::StatusDisplay()
    : available_(false),
      lastRefreshMs_(0),
      lastState_(SafetyState::INIT),
      lastReason_(ReasonCode::STARTUP_SELF_CHECK) {}

bool StatusDisplay::begin() {
    if (!cfg::ENABLE_OLED_DISPLAY) {
        available_ = false;
        return false;
    }

    Wire.begin();
    Wire.setClock(400000L);

    if (!probeI2cDevice(cfg::OLED_I2C_ADDRESS)) {
        available_ = false;
        return false;
    }

    g_oled.begin(&Adafruit128x64, cfg::OLED_I2C_ADDRESS);
    g_oled.setFont(System5x7);
    g_oled.clear();
    g_oled.set2X();
    g_oled.setCursor(16, 1);
    g_oled.print(F("SAFEOPEN"));
    g_oled.set1X();
    g_oled.setCursor(12, 5);
    g_oled.print(F("Initializing..."));

    available_   = true;
    lastRefreshMs_ = millis();
    return true;
}

void StatusDisplay::update(uint32_t nowMs, const DisplayContext& ctx) {
    if (!available_) {
        return;
    }

    const bool urgent =
        (ctx.decision.state != lastState_) || (ctx.decision.reason != lastReason_);

    if (!urgent &&
        static_cast<uint32_t>(nowMs - lastRefreshMs_) < cfg::DISPLAY_REFRESH_MS) {
        return;
    }

    lastRefreshMs_ = nowMs;
    lastState_     = ctx.decision.state;
    lastReason_    = ctx.decision.reason;
    render(ctx);
}

void StatusDisplay::render(const DisplayContext& ctx) {
    g_oled.clear();
    g_oled.setFont(System5x7);

    // Row 0: Prominent primary state banner (2x scale, 10 chars wide max fits 128 px)
    g_oled.set2X();
    g_oled.setCursor(0, 0);
    switch (ctx.decision.state) {
        case SafetyState::SAFE:
            g_oled.print(F("SAFE"));
            break;
        case SafetyState::WARNING:
            g_oled.print(F("WARNING!"));
            break;
        case SafetyState::DANGER:
            g_oled.print(F("DANGER!!"));
            break;
        case SafetyState::CAUTION_DEGRADED:
            g_oled.print(F("DEGRADED"));
            break;
        case SafetyState::INIT:
        default:
            g_oled.print(F("INIT..."));
            break;
    }

    // Row 2: Passenger-facing action instruction
    g_oled.set1X();
    g_oled.setCursor(0, 2);
    switch (ctx.decision.state) {
        case SafetyState::SAFE:
            g_oled.print(F("CLEAR - DOOR UNLOCKED"));
            break;
        case SafetyState::WARNING:
            g_oled.print(F("CHECK TRAFFIC! HOLD"));
            break;
        case SafetyState::DANGER:
            g_oled.print(F("STOP! DOOR LOCKED"));
            break;
        case SafetyState::CAUTION_DEGRADED:
            g_oled.print(F("SENSOR FAULT: CAUTION"));
            break;
        case SafetyState::INIT:
        default:
            g_oled.print(F("SELF-CHECK IN PROG."));
            break;
    }

    // Row 3: Visual separator
    g_oled.setCursor(0, 3);
    g_oled.print(F("---------------------"));

    // Row 4: Filtered ultrasonic distance
    g_oled.setCursor(0, 4);
    g_oled.print(F("Dist: "));
    if (ctx.ultrasonicValid) {
        g_oled.print(static_cast<int>(ctx.distanceCm));
        g_oled.print(F(" cm"));
    } else {
        g_oled.print(F("INVALID"));
    }

    // Row 5: Vision & inference telemetry summary
    g_oled.setCursor(0, 5);
    g_oled.print(F("Cam:"));
    g_oled.print(cameraStatusToString(ctx.cameraStatus));
    g_oled.print(F(" AI:"));
    if (ctx.decision.commTimedOut) {
        g_oled.print(F("LOST"));
    } else if (ctx.inferenceStatus == InferenceStatus::OK) {
        g_oled.print(visionLabelToString(ctx.visionLabel));
        g_oled.print(' ');
        g_oled.print(static_cast<uint16_t>(ctx.confidenceX1000 / 10));
        g_oled.print('%');
    } else {
        g_oled.print(inferenceStatusToString(ctx.inferenceStatus));
    }

    // Row 6: Servo angle & lock command
    g_oled.setCursor(0, 6);
    g_oled.print(ctx.decision.lockCommand == LockCommand::LOCKED_RESTRICTED
                     ? F("DOOR: LOCKED   (")
                     : F("DOOR: UNLOCKED ("));
    g_oled.print(ctx.servoAngleDeg);
    g_oled.print(F("d)"));

    // Row 7: Decision reason code
    g_oled.setCursor(0, 7);
    g_oled.print(F("Why: "));
    g_oled.print(reasonCodeToString(ctx.decision.reason));
}

}  // namespace safeopen

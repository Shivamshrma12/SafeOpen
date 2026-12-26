#include "display.h"

#include <Arduino.h>
#include <Wire.h>
#include <Adafruit_GFX.h>
#include <Adafruit_SSD1306.h>
#include "config.h"

namespace safeopen {

namespace {
Adafruit_SSD1306 g_oled(cfg::OLED_WIDTH, cfg::OLED_HEIGHT, &Wire, cfg::OLED_RESET_PIN);
}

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
    if (!g_oled.begin(SSD1306_SWITCHCAPVCC, cfg::OLED_I2C_ADDRESS)) {
        available_ = false;
        return false;
    }

    available_ = true;
    g_oled.clearDisplay();
    g_oled.setTextColor(SSD1306_WHITE);
    g_oled.setTextSize(2);
    g_oled.setCursor(14, 14);
    g_oled.println(F("SAFEOPEN"));
    g_oled.setTextSize(1);
    g_oled.setCursor(10, 40);
    g_oled.println(F("Initializing..."));
    g_oled.display();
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
    g_oled.clearDisplay();
    g_oled.setTextColor(SSD1306_WHITE);

    // Inverted header banner showing primary safety state
    g_oled.fillRect(0, 0, cfg::OLED_WIDTH, 16, SSD1306_WHITE);
    g_oled.setTextColor(SSD1306_BLACK, SSD1306_WHITE);
    g_oled.setTextSize(1);
    g_oled.setCursor(4, 4);

    switch (ctx.decision.state) {
        case SafetyState::SAFE:
            g_oled.print(F("STATE: SAFE"));
            break;
        case SafetyState::WARNING:
            g_oled.print(F("STATE: WARNING!"));
            break;
        case SafetyState::DANGER:
            g_oled.print(F("STATE: DANGER!!"));
            break;
        case SafetyState::CAUTION_DEGRADED:
            g_oled.print(F("STATE: DEGRADED"));
            break;
        case SafetyState::INIT:
        default:
            g_oled.print(F("STATE: INIT"));
            break;
    }

    // Passenger-facing primary instruction line
    g_oled.setTextColor(SSD1306_WHITE, SSD1306_BLACK);
    g_oled.setCursor(0, 20);
    switch (ctx.decision.state) {
        case SafetyState::SAFE:
            g_oled.println(F("CLEAR - DOOR UNLOCKED"));
            break;
        case SafetyState::WARNING:
            g_oled.println(F("CHECK TRAFFIC! HOLD"));
            break;
        case SafetyState::DANGER:
            g_oled.println(F("STOP! DOOR LOCKED"));
            break;
        case SafetyState::CAUTION_DEGRADED:
            g_oled.println(F("SENSOR FAULT: CAUTION"));
            break;
        case SafetyState::INIT:
        default:
            g_oled.println(F("SELF-CHECK IN PROG."));
            break;
    }

    // Divider line
    g_oled.drawFastHLine(0, 31, cfg::OLED_WIDTH, SSD1306_WHITE);

    // Ultrasonic distance readout
    g_oled.setCursor(0, 35);
    g_oled.print(F("Dist: "));
    if (ctx.ultrasonicValid) {
        g_oled.print(static_cast<int>(ctx.distanceCm));
        g_oled.print(F(" cm"));
    } else {
        g_oled.print(F("INVALID"));
    }

    // Vision status readout
    g_oled.setCursor(0, 45);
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

    // Door actuator & reason summary
    g_oled.setCursor(0, 55);
    g_oled.print(ctx.decision.lockCommand == LockCommand::LOCKED_RESTRICTED
                     ? F("LOCK:")
                     : F("OPEN:"));
    g_oled.print(ctx.servoAngleDeg);
    g_oled.print(F("d "));
    g_oled.print(reasonCodeToString(ctx.decision.reason));

    g_oled.display();
}

}  // namespace safeopen

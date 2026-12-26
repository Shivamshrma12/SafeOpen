#include <Arduino.h>
#include <SoftwareSerial.h>
#include <avr/wdt.h>

#include "config.h"
#include "safety_logic.h"
#include "ultrasonic.h"
#include "door_control.h"
#include "comm_link.h"
#include "display.h"
#include "alert.h"

namespace {

using namespace safeopen;

SoftwareSerial     g_camSerial(cfg::PIN_CAM_UART_RX, cfg::PIN_CAM_UART_TX);
UltrasonicSensor   g_ultrasonic(cfg::PIN_ULTRASONIC_TRIG, cfg::PIN_ULTRASONIC_ECHO);
DoorController     g_door(cfg::PIN_DOOR_SERVO);
CommProtocolParser g_commParser;
StatusDisplay      g_display;
AlertController    g_alerts(cfg::PIN_LED_SAFE,
                            cfg::PIN_LED_WARN,
                            cfg::PIN_LED_DANGER,
                            cfg::PIN_LED_LOCKED,
                            cfg::PIN_BUZZER);
SafetyEngine       g_safety;

uint32_t g_lastDebugMs = 0;
uint32_t g_lastPingMs  = 0;
uint32_t g_pingSeq     = 0;

SafetyConfig buildSafetyConfigFromHeader() {
    SafetyConfig c{};
    c.dangerDistanceCm           = cfg::DANGER_DISTANCE_CM;
    c.warningDistanceCm          = cfg::WARNING_DISTANCE_CM;
    c.safeClearHysteresisCm      = cfg::SAFE_CLEAR_HYST_CM;
    c.approachSpeedWarnCmPerS    = cfg::APPROACH_WARN_CM_PER_S;
    c.approachZoneMarginCm       = cfg::APPROACH_ZONE_MARGIN_CM;
    c.visionConfidenceThreshold  = cfg::VISION_CONF_THRESHOLD;
    c.startupWarmupMs            = cfg::STARTUP_WARMUP_MS;
    c.dangerHoldMs               = cfg::DANGER_HOLD_MS;
    c.warningToSafeDebounceMs    = cfg::WARN_TO_SAFE_DEBOUNCE_MS;
    c.commTimeoutMs              = cfg::COMM_TIMEOUT_MS;
    c.maxInvalidUltrasonicStreak = cfg::MAX_INVALID_US_STREAK;
    c.degradedRestrictDoor       = cfg::DEGRADED_RESTRICT_DOOR;
    return c;
}

void sendCameraPing(uint32_t nowMs) {
    char payload[32];
    ++g_pingSeq;
    snprintf(payload, sizeof(payload), "SO,CMD,%lu,PING",
             static_cast<unsigned long>(g_pingSeq));
    const uint8_t crc = CommProtocolParser::computeXorChecksum(
        payload, static_cast<uint16_t>(strlen(payload)));

    g_camSerial.print('$');
    g_camSerial.print(payload);
    g_camSerial.print('*');
    if (crc < 0x10) {
        g_camSerial.print('0');
    }
    g_camSerial.print(crc, HEX);
    g_camSerial.print('\n');
    g_lastPingMs = nowMs;
}

void logStatus(const SafetyDecision& decision,
               const UltrasonicReading& us,
               const VisionTelemetry& vt,
               bool isTransition) {
    if (!cfg::ENABLE_SERIAL_DEBUG) {
        return;
    }

    Serial.print(isTransition ? F("[STATE] ") : F("[HB] "));
    Serial.print(safetyStateToString(decision.state));
    Serial.print(F(" | lock="));
    Serial.print(decision.lockCommand == LockCommand::LOCKED_RESTRICTED ? F("LOCKED") : F("UNLOCKED"));
    Serial.print(F(" | angle="));
    Serial.print(g_door.currentAngleDeg());
    Serial.print(F("->"));
    Serial.print(g_door.targetAngleDeg());
    Serial.print(F(" | reason="));
    Serial.print(reasonCodeToString(decision.reason));
    Serial.print(F(" | us="));
    if (us.valid) {
        Serial.print(us.filteredDistanceCm, 1);
        Serial.print(F("cm("));
        Serial.print(us.approachSpeedCmPerS, 1);
        Serial.print(F("cm/s)"));
    } else {
        Serial.print(F("INV("));
        Serial.print(us.invalidStreak);
        Serial.print(')');
    }
    Serial.print(F(" | cam="));
    Serial.print(cameraStatusToString(vt.cameraStatus));
    Serial.print(F(" inf="));
    Serial.print(inferenceStatusToString(vt.inferenceStatus));
    Serial.print(F(" lbl="));
    Serial.print(visionLabelToString(vt.label));
    Serial.print(F(" conf="));
    Serial.print(vt.confidenceX1000);
    Serial.print(F(" | link="));
    Serial.print(decision.commTimedOut ? F("TIMEOUT") : F("OK"));
    Serial.print(F(" rx="));
    Serial.print(vt.validFrames);
    Serial.print(F(" crcErr="));
    Serial.println(vt.checksumErrors);
}

}  // namespace

void setup() {
    // Disable watchdog during early init to prevent reset loops
    wdt_disable();

    if (cfg::ENABLE_SERIAL_DEBUG) {
        Serial.begin(cfg::DEBUG_SERIAL_BAUD);
        Serial.println(F("SAFEOPEN Arduino Controller Booting..."));
    }

    pinMode(cfg::PIN_TEST_BUTTON, INPUT_PULLUP);

    // Move door mechanism to safe restricted position immediately
    g_door.begin();
    g_alerts.begin();
    g_ultrasonic.begin();
    g_camSerial.begin(cfg::CAM_UART_BAUD);

    const bool oledOk = g_display.begin();
    if (cfg::ENABLE_SERIAL_DEBUG) {
        Serial.print(F("[INIT] OLED: "));
        Serial.println(oledOk ? F("OK") : F("UNAVAILABLE (continuing without OLED)"));
        Serial.print(F("[INIT] Servo safe startup angle: "));
        Serial.println(cfg::SERVO_ANGLE_RESTRICTED_DEG);
    }

    g_safety.setConfig(buildSafetyConfigFromHeader());
    g_safety.reset(millis());

    if (cfg::ENABLE_WATCHDOG) {
        wdt_enable(WDTO_2S);
    }

    g_lastDebugMs = millis();
    g_lastPingMs  = millis();
}

void loop() {
    if (cfg::ENABLE_WATCHDOG) {
        wdt_reset();
    }

    const uint32_t nowMs = millis();

    // 1. Drain any incoming vision telemetry bytes from ESP32-CAM
    while (g_camSerial.available() > 0) {
        const char ch = static_cast<char>(g_camSerial.read());
        g_commParser.feedByte(ch, nowMs);
    }

    // 2. Periodic keep-alive ping to ESP32-CAM (safe over 5V->3.3V divider)
    if (static_cast<uint32_t>(nowMs - g_lastPingMs) >= cfg::CAM_PING_INTERVAL_MS) {
        sendCameraPing(nowMs);
    }

    // 3. Scheduled ultrasonic range sample (median filtered)
    g_ultrasonic.update(nowMs);

    // 4. Evaluate safety decision state machine
    const UltrasonicReading& us = g_ultrasonic.latest();
    const VisionTelemetry&   vt = g_commParser.telemetry();

    SensorSnapshot snapshot{};
    snapshot.nowMs                   = nowMs;
    snapshot.ultrasonicValid         = us.valid;
    snapshot.distanceCm              = us.filteredDistanceCm;
    snapshot.approachSpeedCmPerS     = us.approachSpeedCmPerS;
    snapshot.invalidUltrasonicStreak = us.invalidStreak;
    snapshot.commFrameReceived       = vt.hasReceivedFrame;
    snapshot.lastCommFrameMs         = vt.lastValidFrameMs;
    snapshot.cameraStatus            = vt.cameraStatus;
    snapshot.inferenceStatus         = vt.inferenceStatus;
    snapshot.visionLabel             = vt.label;
    snapshot.visionConfidence        = static_cast<float>(vt.confidenceX1000) * 0.001f;

    const SafetyDecision decision = g_safety.evaluate(snapshot);

    // 5. Actuate door lock (non-blocking smooth slew, deduplicated commands)
    g_door.applyCommand(decision.lockCommand);
    g_door.update(nowMs);

    // 6. Update visual LED alerts and optional buzzer
    g_alerts.update(nowMs, decision.state, decision.lockCommand);

    // 7. Update OLED display (throttled unless state/reason changed)
    DisplayContext dctx{};
    dctx.decision        = decision;
    dctx.ultrasonicValid = us.valid;
    dctx.distanceCm      = us.filteredDistanceCm;
    dctx.cameraStatus    = vt.cameraStatus;
    dctx.inferenceStatus = vt.inferenceStatus;
    dctx.visionLabel     = vt.label;
    dctx.confidenceX1000 = vt.confidenceX1000;
    dctx.servoAngleDeg   = g_door.currentAngleDeg();
    g_display.update(nowMs, dctx);

    // 8. Serial debug output: log immediately on state transitions + heartbeat
    if (decision.stateChanged) {
        logStatus(decision, us, vt, true);
        g_lastDebugMs = nowMs;
    } else if (static_cast<uint32_t>(nowMs - g_lastDebugMs) >= cfg::DEBUG_HEARTBEAT_MS) {
        logStatus(decision, us, vt, false);
        g_lastDebugMs = nowMs;
    }
}

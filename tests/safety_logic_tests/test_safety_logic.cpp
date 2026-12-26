#include <cassert>
#include <cmath>
#include <cstdio>
#include <cstring>

#include "safety_logic.h"
#include "comm_link.h"

using namespace safeopen;

namespace {

int g_passed = 0;

SensorSnapshot makeHealthySnapshot(uint32_t nowMs, float distanceCm) {
    SensorSnapshot s{};
    s.nowMs                   = nowMs;
    s.ultrasonicValid         = true;
    s.distanceCm              = distanceCm;
    s.approachSpeedCmPerS     = 0.0f;
    s.invalidUltrasonicStreak = 0;
    s.commFrameReceived       = true;
    s.lastCommFrameMs         = nowMs;
    s.cameraStatus            = CameraStatus::OK;
    s.inferenceStatus         = InferenceStatus::OK;
    s.visionLabel             = VisionLabel::NO_VEHICLE;
    s.visionConfidence        = 0.90f;
    return s;
}

void buildValidFrame(char* out, size_t outSize, const char* payload) {
    const uint8_t crc = CommProtocolParser::computeXorChecksum(
        payload, static_cast<uint16_t>(std::strlen(payload)));
    std::snprintf(out, outSize, "$%s*%02X\n", payload, crc);
}

void feedString(CommProtocolParser& parser, const char* str, uint32_t nowMs, bool& gotFrame) {
    gotFrame = false;
    for (size_t i = 0; str[i] != '\0'; ++i) {
        if (parser.feedByte(str[i], nowMs)) {
            gotFrame = true;
        }
    }
}

void testCase1_NoVehicleDetected() {
    SafetyEngine engine;
    engine.reset(0);
    // Past warmup (500 ms) and debounce (800 ms)
    SafetyDecision d = engine.evaluate(makeHealthySnapshot(600, 260.0f));
    assert(d.state == SafetyState::INIT);
    assert(d.lockCommand == LockCommand::LOCKED_RESTRICTED);

    d = engine.evaluate(makeHealthySnapshot(1450, 260.0f));
    assert(d.state == SafetyState::SAFE);
    assert(d.lockCommand == LockCommand::UNLOCKED);
    assert(d.reason == ReasonCode::CLEAR);
    ++g_passed;
    std::puts("[PASS] TC-01 No vehicle detected -> SAFE / UNLOCKED");
}

void testCase2_VehicleAtSafeDistance() {
    SafetyEngine engine;
    engine.reset(0);
    SensorSnapshot s = makeHealthySnapshot(600, 250.0f);
    s.visionLabel      = VisionLabel::VEHICLE;
    s.visionConfidence = 0.85f;
    // Confident vehicle even at 250 cm escalates to WARNING for safety
    SafetyDecision d = engine.evaluate(s);
    assert(d.state == SafetyState::WARNING);
    assert(d.lockCommand == LockCommand::LOCKED_RESTRICTED);
    assert(d.reason == ReasonCode::VISION_VEHICLE_WARNING);

    // Low-confidence noise below 0.65 threshold at safe distance stays clear
    s.visionConfidence = 0.40f;
    engine.reset(0);
    engine.evaluate(makeHealthySnapshot(600, 250.0f));
    s.nowMs = 1500;
    s.lastCommFrameMs = 1500;
    d = engine.evaluate(s);
    assert(d.state == SafetyState::SAFE);
    assert(d.lockCommand == LockCommand::UNLOCKED);
    ++g_passed;
    std::puts("[PASS] TC-02 Safe distance with low/high confidence vision");
}

void testCase3_WarningDistance() {
    SafetyEngine engine;
    engine.reset(0);
    SafetyDecision d = engine.evaluate(makeHealthySnapshot(700, 140.0f));
    assert(d.state == SafetyState::WARNING);
    assert(d.lockCommand == LockCommand::LOCKED_RESTRICTED);
    assert(d.reason == ReasonCode::PROXIMITY_WARNING);
    ++g_passed;
    std::puts("[PASS] TC-03 Warning distance (140 cm) -> WARNING / LOCKED");
}

void testCase4_DangerDistanceAndFused() {
    SafetyEngine engine;
    engine.reset(0);
    SafetyDecision d = engine.evaluate(makeHealthySnapshot(200, 50.0f));
    // Overrides startup warmup immediately
    assert(d.state == SafetyState::DANGER);
    assert(d.lockCommand == LockCommand::LOCKED_RESTRICTED);
    assert(d.reason == ReasonCode::PROXIMITY_DANGER);

    // Fused threat in warning zone (150 cm + VEH 0.80) escalates to DANGER
    engine.reset(0);
    SensorSnapshot s = makeHealthySnapshot(700, 150.0f);
    s.visionLabel      = VisionLabel::VEHICLE;
    s.visionConfidence = 0.80f;
    d = engine.evaluate(s);
    assert(d.state == SafetyState::DANGER);
    assert(d.reason == ReasonCode::FUSED_VEHICLE_DANGER);
    ++g_passed;
    std::puts("[PASS] TC-04 Danger distance & fused threat -> DANGER / LOCKED");
}

void testCase5_InvalidUltrasonic() {
    SafetyEngine engine;
    engine.reset(0);
    SensorSnapshot s = makeHealthySnapshot(700, 0.0f);
    s.ultrasonicValid         = false;
    s.invalidUltrasonicStreak = 3;
    SafetyDecision d = engine.evaluate(s);
    assert(d.state == SafetyState::CAUTION_DEGRADED);
    assert(d.lockCommand == LockCommand::LOCKED_RESTRICTED);
    assert(d.reason == ReasonCode::ULTRASONIC_FAULT);
    assert(d.ultrasonicFault);
    ++g_passed;
    std::puts("[PASS] TC-05 Invalid ultrasonic streak -> DEGRADED / LOCKED");
}

void testCase6_CameraInitFailure() {
    SafetyEngine engine;
    engine.reset(0);
    SensorSnapshot s = makeHealthySnapshot(700, 260.0f);
    s.cameraStatus    = CameraStatus::ERROR;
    s.inferenceStatus = InferenceStatus::UNAVAILABLE;
    s.visionLabel     = VisionLabel::UNKNOWN;
    SafetyDecision d = engine.evaluate(s);
    assert(d.state == SafetyState::CAUTION_DEGRADED);
    assert(d.lockCommand == LockCommand::LOCKED_RESTRICTED);
    assert(d.reason == ReasonCode::CAMERA_FAULT);
    ++g_passed;
    std::puts("[PASS] TC-06 Camera init failure -> DEGRADED / LOCKED");
}

void testCase7_InferenceUnavailable() {
    SafetyEngine engine;
    engine.reset(0);
    SensorSnapshot s = makeHealthySnapshot(700, 260.0f);
    s.cameraStatus    = CameraStatus::OK;
    s.inferenceStatus = InferenceStatus::UNAVAILABLE;
    s.visionLabel     = VisionLabel::UNKNOWN;
    s.visionConfidence = 0.0f;
    SafetyDecision d = engine.evaluate(s);
    assert(d.state == SafetyState::CAUTION_DEGRADED);
    assert(d.lockCommand == LockCommand::LOCKED_RESTRICTED);
    assert(d.reason == ReasonCode::INFERENCE_UNAVAILABLE);
    ++g_passed;
    std::puts("[PASS] TC-07 Inference unavailable -> DEGRADED / LOCKED");
}

void testCase8_CommFailure() {
    SafetyEngine engine;
    engine.reset(0);
    SensorSnapshot s = makeHealthySnapshot(5000, 260.0f);
    s.lastCommFrameMs = 1000;  // 4000 ms silence > 2500 ms timeout
    SafetyDecision d = engine.evaluate(s);
    assert(d.state == SafetyState::CAUTION_DEGRADED);
    assert(d.commTimedOut);
    assert(d.lockCommand == LockCommand::LOCKED_RESTRICTED);
    assert(d.reason == ReasonCode::COMM_TIMEOUT);
    ++g_passed;
    std::puts("[PASS] TC-08 UART comm timeout -> DEGRADED / LOCKED");
}

void testCase9_RecoveryAfterDangerClears() {
    SafetyEngine engine;
    engine.reset(0);

    // Enter DANGER at t=1000 ms -> hold until t=3000 ms
    SafetyDecision d = engine.evaluate(makeHealthySnapshot(1000, 45.0f));
    assert(d.state == SafetyState::DANGER);

    // Target moves away to 260 cm at t=2000 ms -> still inside 2 s hold
    d = engine.evaluate(makeHealthySnapshot(2000, 260.0f));
    assert(d.state == SafetyState::DANGER);
    assert(d.reason == ReasonCode::DANGER_HOLD_ACTIVE);
    assert(d.dangerHoldRemainingMs == 1000UL);

    // Hold expired at t=3100 ms -> enters WARNING recovery debounce
    d = engine.evaluate(makeHealthySnapshot(3100, 260.0f));
    assert(d.state == SafetyState::WARNING);
    assert(d.reason == ReasonCode::RECOVERY_DEBOUNCE);
    assert(d.lockCommand == LockCommand::LOCKED_RESTRICTED);

    // After 800 ms debounce at t=3950 ms -> returns to SAFE / UNLOCKED
    d = engine.evaluate(makeHealthySnapshot(3950, 260.0f));
    assert(d.state == SafetyState::SAFE);
    assert(d.lockCommand == LockCommand::UNLOCKED);
    assert(d.reason == ReasonCode::CLEAR);
    ++g_passed;
    std::puts("[PASS] TC-09 Recovery after danger hold + debounce");
}

void testCase10_HysteresisAndApproachSpeed() {
    SafetyEngine engine;
    engine.reset(0);

    // Enter WARNING at 170 cm
    SafetyDecision d = engine.evaluate(makeHealthySnapshot(700, 170.0f));
    assert(d.state == SafetyState::WARNING);

    // 190 cm is > 180 cm but <= 200 cm hysteresis boundary -> stays WARNING
    d = engine.evaluate(makeHealthySnapshot(900, 190.0f));
    assert(d.state == SafetyState::WARNING);

    // Fast closing object at 220 cm (>= 20 cm/s within 240 cm) triggers WARNING
    engine.reset(0);
    SensorSnapshot s = makeHealthySnapshot(1500, 220.0f);
    s.approachSpeedCmPerS = 35.0f;
    d = engine.evaluate(s);
    assert(d.state == SafetyState::WARNING);
    assert(d.reason == ReasonCode::APPROACHING_OBJECT);
    ++g_passed;
    std::puts("[PASS] TC-10 Hysteresis boundary & closing-speed warning");
}

void testCase11_CommProtocolParser() {
    CommProtocolParser parser;
    char frame[96];
    bool got = false;

    buildValidFrame(frame, sizeof(frame), "SO,DET,42,OK,OK,VEH,872,15420");
    feedString(parser, frame, 15500, got);
    assert(got);
    assert(parser.telemetry().validFrames == 1);
    assert(parser.telemetry().lastSequence == 42);
    assert(parser.telemetry().cameraStatus == CameraStatus::OK);
    assert(parser.telemetry().inferenceStatus == InferenceStatus::OK);
    assert(parser.telemetry().label == VisionLabel::VEHICLE);
    assert(parser.telemetry().confidenceX1000 == 872);

    // Corrupt checksum must be rejected
    feedString(parser, "$SO,DET,43,OK,OK,NONE,900,15700*00\n", 15800, got);
    assert(!got);
    assert(parser.telemetry().checksumErrors == 1);
    assert(parser.telemetry().validFrames == 1);
    ++g_passed;
    std::puts("[PASS] TC-11 UART protocol parser valid frame & CRC rejection");
}

}  // namespace

int main() {
    testCase1_NoVehicleDetected();
    testCase2_VehicleAtSafeDistance();
    testCase3_WarningDistance();
    testCase4_DangerDistanceAndFused();
    testCase5_InvalidUltrasonic();
    testCase6_CameraInitFailure();
    testCase7_InferenceUnavailable();
    testCase8_CommFailure();
    testCase9_RecoveryAfterDangerClears();
    testCase10_HysteresisAndApproachSpeed();
    testCase11_CommProtocolParser();

    std::printf("\nAll %d C++ unit tests passed.\n", g_passed);
    return 0;
}

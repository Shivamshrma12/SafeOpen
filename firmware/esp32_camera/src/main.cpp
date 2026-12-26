#include <Arduino.h>
#include <esp_idf_version.h>
#include <esp_task_wdt.h>

#include "config.h"
#include "camera.h"
#include "vehicle_detection.h"
#include "comm_tx.h"

namespace {

using namespace safeopen;

HardwareSerial       g_linkSerial(2);
CameraModule         g_camera;
VehicleDetector      g_detector;
TelemetryTransmitter g_tx(g_linkSerial);

uint32_t        g_lastFrameMs     = 0;
uint32_t        g_lastHeartbeatMs = 0;
uint32_t        g_lastLedToggleMs = 0;
bool            g_ledOn           = false;
DetectionResult g_lastResult{
    DetInferenceStatus::UNAVAILABLE, DetLabel::UNKNOWN, 0.0f, 0, 0
};

void updateStatusLed(uint32_t nowMs) {
    // Active-LOW onboard red LED on GPIO33:
    //   - Fast blink (150 ms): camera error
    //   - Slow blink (700 ms): camera OK, model unavailable
    //   - Solid ON           : camera OK and model active
    if (g_camera.state() == CamState::READY && g_detector.isModelAvailable()) {
        digitalWrite(cam_cfg::PIN_STATUS_LED, LOW);
        return;
    }

    const uint32_t periodMs = (g_camera.state() == CamState::ERROR) ? 150UL : 700UL;
    if (static_cast<uint32_t>(nowMs - g_lastLedToggleMs) >= periodMs) {
        g_ledOn = !g_ledOn;
        g_lastLedToggleMs = nowMs;
        digitalWrite(cam_cfg::PIN_STATUS_LED, g_ledOn ? LOW : HIGH);
    }
}

}  // namespace

void setup() {
    pinMode(cam_cfg::PIN_STATUS_LED, OUTPUT);
    digitalWrite(cam_cfg::PIN_STATUS_LED, HIGH);  // Active-LOW off during boot

    if (cam_cfg::ENABLE_SERIAL_DEBUG) {
        Serial.begin(cam_cfg::DEBUG_SERIAL_BAUD);
        delay(200);
        Serial.println("SAFEOPEN ESP32-CAM Vision Module Booting...");
    }

    // Initialize UART2 telemetry link to Arduino Uno
    g_tx.begin(cam_cfg::ARDUINO_UART_BAUD,
               cam_cfg::PIN_UART_RX,
               cam_cfg::PIN_UART_TX);

    // Initialize camera & detector (both handle failure without halting)
    const bool camOk = g_camera.begin();
    const bool aiOk  = g_detector.begin();

    if (cam_cfg::ENABLE_SERIAL_DEBUG) {
        Serial.printf("[INIT] Camera=%s | AI=%s | UART2 TX=%d RX=%d @ %lu baud\n",
                      camOk ? "OK" : "ERR",
                      aiOk ? "LOADED" : "UNAVAIL",
                      cam_cfg::PIN_UART_TX,
                      cam_cfg::PIN_UART_RX,
                      static_cast<unsigned long>(cam_cfg::ARDUINO_UART_BAUD));
    }

    // Enable ESP32 task watchdog so firmware recovers if driver stalls
#if ESP_IDF_VERSION_MAJOR >= 5
    const esp_task_wdt_config_t wdtCfg = {
        .timeout_ms     = cam_cfg::WATCHDOG_TIMEOUT_SEC * 1000UL,
        .idle_core_mask = 0,
        .trigger_panic  = true
    };
    esp_task_wdt_init(&wdtCfg);
#else
    esp_task_wdt_init(cam_cfg::WATCHDOG_TIMEOUT_SEC, true);
#endif
    esp_task_wdt_add(nullptr);

    const uint32_t nowMs = millis();
    g_lastFrameMs     = nowMs;
    g_lastHeartbeatMs = nowMs;
    g_lastLedToggleMs = nowMs;

    // Emit immediate startup heartbeat so Arduino sees link health early
    g_tx.sendHeartbeat(g_camera.statusToken(), g_lastResult, nowMs);
}

void loop() {
    esp_task_wdt_reset();
    const uint32_t nowMs = millis();

    // 1. Answer keep-alive PING from Arduino promptly
    if (g_tx.pollForPing()) {
        g_tx.sendHeartbeat(g_camera.statusToken(), g_lastResult, nowMs);
    }

    // 2. Recover camera after init or capture streak errors
    if (g_camera.state() == CamState::ERROR) {
        g_camera.reinitialize(nowMs);
    }

    // 3. Periodic capture and classification
    if (static_cast<uint32_t>(nowMs - g_lastFrameMs) >= cam_cfg::FRAME_INTERVAL_MS) {
        g_lastFrameMs = nowMs;

        if (g_camera.state() == CamState::READY) {
            camera_fb_t* fb = g_camera.captureFrame();
            if (fb != nullptr) {
                g_lastResult = g_detector.classify(fb);
                g_camera.releaseFrame(fb);
            } else {
                g_lastResult.status          = DetInferenceStatus::ERROR;
                g_lastResult.label           = DetLabel::UNKNOWN;
                g_lastResult.confidence      = 0.0f;
                g_lastResult.confidenceX1000 = 0;
                g_lastResult.inferenceTimeMs = 0;
            }
        } else {
            g_lastResult.status          = DetInferenceStatus::UNAVAILABLE;
            g_lastResult.label           = DetLabel::UNKNOWN;
            g_lastResult.confidence      = 0.0f;
            g_lastResult.confidenceX1000 = 0;
            g_lastResult.inferenceTimeMs = 0;
        }

        g_tx.sendDetection(g_camera.statusToken(), g_lastResult, nowMs);

        if (cam_cfg::ENABLE_SERIAL_DEBUG) {
            Serial.printf("[TX] cam=%s inf=%s lbl=%s conf=%u t_ms=%lu\n",
                          g_camera.statusToken(),
                          VehicleDetector::inferenceStatusToken(g_lastResult.status),
                          VehicleDetector::labelToken(g_lastResult.label),
                          static_cast<unsigned>(g_lastResult.confidenceX1000),
                          static_cast<unsigned long>(g_lastResult.inferenceTimeMs));
        }
    }

    // 4. Periodic heartbeat frame
    if (static_cast<uint32_t>(nowMs - g_lastHeartbeatMs) >= cam_cfg::HEARTBEAT_INTERVAL_MS) {
        g_lastHeartbeatMs = nowMs;
        g_tx.sendHeartbeat(g_camera.statusToken(), g_lastResult, nowMs);
    }

    // 5. Status LED update
    updateStatusLed(nowMs);
}

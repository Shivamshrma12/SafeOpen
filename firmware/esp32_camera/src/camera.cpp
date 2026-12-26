#include "camera.h"

#include <Arduino.h>
#include "config.h"

namespace safeopen {

CameraModule::CameraModule()
    : state_(CamState::INIT),
      psramAvailable_(false),
      captureFailStreak_(0),
      lastInitAttemptMs_(0) {}

bool CameraModule::begin() {
    pinMode(cam_cfg::PIN_FLASH_LED, OUTPUT);
    digitalWrite(cam_cfg::PIN_FLASH_LED, cam_cfg::ENABLE_FLASH_LED ? HIGH : LOW);

    psramAvailable_ = psramFound();

    camera_config_t config{};
    config.ledc_channel = LEDC_CHANNEL_0;
    config.ledc_timer   = LEDC_TIMER_0;
    config.pin_d0       = cam_cfg::CAM_PIN_D0;
    config.pin_d1       = cam_cfg::CAM_PIN_D1;
    config.pin_d2       = cam_cfg::CAM_PIN_D2;
    config.pin_d3       = cam_cfg::CAM_PIN_D3;
    config.pin_d4       = cam_cfg::CAM_PIN_D4;
    config.pin_d5       = cam_cfg::CAM_PIN_D5;
    config.pin_d6       = cam_cfg::CAM_PIN_D6;
    config.pin_d7       = cam_cfg::CAM_PIN_D7;
    config.pin_xclk     = cam_cfg::CAM_PIN_XCLK;
    config.pin_pclk     = cam_cfg::CAM_PIN_PCLK;
    config.pin_vsync    = cam_cfg::CAM_PIN_VSYNC;
    config.pin_href     = cam_cfg::CAM_PIN_HREF;
    config.pin_sccb_sda = cam_cfg::CAM_PIN_SIOD;
    config.pin_sccb_scl = cam_cfg::CAM_PIN_SIOC;
    config.pin_pwdn     = cam_cfg::CAM_PIN_PWDN;
    config.pin_reset    = cam_cfg::CAM_PIN_RESET;
    config.xclk_freq_hz = cam_cfg::XCLK_FREQ_HZ;

    // RGB565 allows direct pixel extraction for Edge Impulse without JPEG decode
    // overhead. When PSRAM is unavailable, fall back to a smaller frame size.
    config.pixel_format = PIXFORMAT_RGB565;
    if (psramAvailable_) {
        config.frame_size   = FRAMESIZE_QVGA;   // 320 x 240
        config.fb_count     = 2;
        config.fb_location  = CAMERA_FB_IN_PSRAM;
        config.grab_mode    = CAMERA_GRAB_LATEST;
    } else {
        config.frame_size   = FRAMESIZE_QQVGA;  // 160 x 120
        config.fb_count     = 1;
        config.fb_location  = CAMERA_FB_IN_DRAM;
        config.grab_mode    = CAMERA_GRAB_WHEN_EMPTY;
    }
    config.jpeg_quality = 12;

    lastInitAttemptMs_ = millis();
    const esp_err_t err = esp_camera_init(&config);
    if (err != ESP_OK) {
        state_ = CamState::ERROR;
        if (cam_cfg::ENABLE_SERIAL_DEBUG) {
            Serial.printf("[CAM] Init failed with error 0x%x\n", static_cast<unsigned>(err));
        }
        return false;
    }

    // Apply conservative sensor tuning for outdoor/daylight vehicle contrast
    sensor_t* sensor = esp_camera_sensor_get();
    if (sensor != nullptr) {
        sensor->set_brightness(sensor, 0);
        sensor->set_contrast(sensor, 1);
        sensor->set_saturation(sensor, 0);
        sensor->set_whitebal(sensor, 1);
        sensor->set_awb_gain(sensor, 1);
        sensor->set_exposure_ctrl(sensor, 1);
        sensor->set_gain_ctrl(sensor, 1);
    }

    captureFailStreak_ = 0;
    state_ = CamState::READY;
    if (cam_cfg::ENABLE_SERIAL_DEBUG) {
        Serial.printf("[CAM] Initialized (%s, %s)\n",
                      psramAvailable_ ? "QVGA 320x240" : "QQVGA 160x120",
                      psramAvailable_ ? "PSRAM" : "DRAM");
    }
    return true;
}

bool CameraModule::reinitialize(uint32_t nowMs) {
    if (static_cast<uint32_t>(nowMs - lastInitAttemptMs_) < cam_cfg::CAM_RETRY_INTERVAL_MS) {
        return false;
    }

    if (cam_cfg::ENABLE_SERIAL_DEBUG) {
        Serial.println("[CAM] Attempting camera recovery...");
    }

    esp_camera_deinit();
    delay(50);
    return begin();
}

camera_fb_t* CameraModule::captureFrame() {
    if (state_ != CamState::READY) {
        return nullptr;
    }

    camera_fb_t* fb = esp_camera_fb_get();
    if (fb == nullptr) {
        if (captureFailStreak_ < 255) {
            ++captureFailStreak_;
        }
        if (captureFailStreak_ >= cam_cfg::MAX_CAPTURE_FAIL_STREAK) {
            state_ = CamState::ERROR;
        }
        if (cam_cfg::ENABLE_SERIAL_DEBUG) {
            Serial.printf("[CAM] Frame capture failed (streak=%u)\n", captureFailStreak_);
        }
        return nullptr;
    }

    captureFailStreak_ = 0;
    return fb;
}

void CameraModule::releaseFrame(camera_fb_t* fb) {
    if (fb != nullptr) {
        esp_camera_fb_return(fb);
    }
}

const char* CameraModule::statusToken() const {
    switch (state_) {
        case CamState::READY: return "OK";
        case CamState::ERROR: return "ERR";
        case CamState::INIT:
        default:              return "INIT";
    }
}

}  // namespace safeopen

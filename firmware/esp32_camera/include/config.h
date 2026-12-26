#ifndef SAFEOPEN_ESP32_CAM_CONFIG_H
#define SAFEOPEN_ESP32_CAM_CONFIG_H

#include <stdint.h>

// ============================================================================
// SAFEOPEN - ESP32-CAM (AI-Thinker) Hardware & Vision Configuration
//
// Pin conflict check:
//   - OV2640 Camera uses: 0, 5, 18, 19, 21, 22, 23, 25, 26, 27, 32, 34, 35, 36, 39
//   - Onboard Flash LED : GPIO 4 (kept off to avoid blinding passengers/glare)
//   - Onboard Status LED: GPIO 33 (active-LOW red LED)
//   - UART0 (USB / MB)  : GPIO 1 (TX), GPIO 3 (RX) (reserved for flash & debug)
//   - UART2 (to Arduino): GPIO 14 (TX), GPIO 13 (RX)
//     (Available because microSD card slot is NOT used; avoids boot strapping
//      pins GPIO 2, GPIO 12, and GPIO 15.)
//
// LOGIC LEVEL WARNING:
//   ESP32-CAM GPIOs are strictly 3.3V tolerant!
//   Connect Arduino TX (5V) -> voltage divider (1k / 2k) -> ESP32-CAM RX (GPIO13).
// ============================================================================

namespace safeopen {
namespace cam_cfg {

// ----------------------------------------------------------------------------
// Serial Interfaces
// ----------------------------------------------------------------------------
constexpr uint32_t DEBUG_SERIAL_BAUD       = 115200UL;
constexpr uint32_t ARDUINO_UART_BAUD       = 19200UL;   // Must match Arduino config.h
constexpr bool     ENABLE_SERIAL_DEBUG     = true;

constexpr int8_t   PIN_UART_TX             = 14;        // ESP32-CAM TX -> Arduino RX (D10)
constexpr int8_t   PIN_UART_RX             = 13;        // ESP32-CAM RX <- divider <- Arduino TX (D11)

// ----------------------------------------------------------------------------
// Onboard LEDs
// ----------------------------------------------------------------------------
constexpr uint8_t  PIN_STATUS_LED          = 33;        // Active-LOW red indicator LED
constexpr uint8_t  PIN_FLASH_LED           = 4;         // High-power white LED (disabled)
constexpr bool     ENABLE_FLASH_LED        = false;

// ----------------------------------------------------------------------------
// AI-Thinker ESP32-CAM OV2640 Camera Pin Map
// ----------------------------------------------------------------------------
constexpr int8_t   CAM_PIN_PWDN            = 32;
constexpr int8_t   CAM_PIN_RESET           = -1;
constexpr int8_t   CAM_PIN_XCLK            = 0;
constexpr int8_t   CAM_PIN_SIOD            = 26;
constexpr int8_t   CAM_PIN_SIOC            = 27;
constexpr int8_t   CAM_PIN_D7              = 35;        // Y9
constexpr int8_t   CAM_PIN_D6              = 34;        // Y8
constexpr int8_t   CAM_PIN_D5              = 39;        // Y7
constexpr int8_t   CAM_PIN_D4              = 36;        // Y6
constexpr int8_t   CAM_PIN_D3              = 21;        // Y5
constexpr int8_t   CAM_PIN_D2              = 19;        // Y4
constexpr int8_t   CAM_PIN_D1              = 18;        // Y3
constexpr int8_t   CAM_PIN_D0              = 5;         // Y2
constexpr int8_t   CAM_PIN_VSYNC           = 25;
constexpr int8_t   CAM_PIN_HREF            = 23;
constexpr int8_t   CAM_PIN_PCLK            = 22;

// ----------------------------------------------------------------------------
// Capture & Timing Parameters
// ----------------------------------------------------------------------------
constexpr uint32_t XCLK_FREQ_HZ            = 20000000UL;
constexpr uint32_t FRAME_INTERVAL_MS       = 250UL;     // 4 Hz capture/inference cycle
constexpr uint32_t HEARTBEAT_INTERVAL_MS   = 1000UL;    // Keep-alive heartbeat rate
constexpr uint32_t CAM_RETRY_INTERVAL_MS   = 3000UL;    // Retry backoff after init failure
constexpr uint8_t  MAX_CAPTURE_FAIL_STREAK = 5;         // Re-init camera after consecutive drops
constexpr uint32_t WATCHDOG_TIMEOUT_SEC    = 10UL;      // ESP32 Task WDT timeout

// ----------------------------------------------------------------------------
// Vehicle Detection Configuration
// ----------------------------------------------------------------------------
constexpr float    CONFIDENCE_THRESHOLD    = 0.65f;     // Matches Arduino VISION_CONF_THRESHOLD
constexpr const char* LABEL_VEHICLE_NAME   = "vehicle";
constexpr const char* LABEL_NO_VEHICLE_NAME = "no_vehicle";

// Edge Impulse model header name (update if your project exports a different name).
// Only included when -DSAFEOPEN_USE_EDGE_IMPULSE is defined in platformio.ini.
#ifndef SAFEOPEN_EI_MODEL_HEADER
#define SAFEOPEN_EI_MODEL_HEADER <safeopen_vehicle_detection_inferencing.h>
#endif

}  // namespace cam_cfg
}  // namespace safeopen

#endif  // SAFEOPEN_ESP32_CAM_CONFIG_H

#ifndef SAFEOPEN_ARDUINO_CONFIG_H
#define SAFEOPEN_ARDUINO_CONFIG_H

#include <stdint.h>

// ============================================================================
// SAFEOPEN - Arduino Controller Hardware & Safety Configuration
// Target: Arduino Uno R3 (ATmega328P, 5V logic, 16 MHz)
//
// All GPIO assignments, thresholds, timings, and actuator angles live here
// so the prototype can be tuned without modifying module logic.
//
// IMPORTANT WIRING SAFETY NOTES:
//   1. DO NOT power the servo motor from an Arduino GPIO or the Uno 5V pin.
//      Use a dedicated regulated 5V supply (>= 1 A for SG90, >= 2 A for MG996R)
//      and connect its GND to Arduino GND (common ground).
//   2. Arduino TX (D11, 5V) MUST pass through a 5V -> 3.3V resistor divider
//      (e.g., 1 kOhm series + 2 kOhm to GND) or logic level shifter before
//      entering ESP32-CAM RX (GPIO13, 3.3V).
// ============================================================================

namespace safeopen {
namespace cfg {

// ----------------------------------------------------------------------------
// Serial Interfaces
// ----------------------------------------------------------------------------
constexpr uint32_t DEBUG_SERIAL_BAUD       = 115200UL;
constexpr uint32_t CAM_UART_BAUD           = 19200UL;  // Reliable for SoftwareSerial on 16 MHz AVR
constexpr bool     ENABLE_SERIAL_DEBUG     = true;
constexpr uint32_t DEBUG_HEARTBEAT_MS      = 1000UL;

// ----------------------------------------------------------------------------
// Pin Assignments (zero conflicts on Arduino Uno R3)
//   D0 / D1 : Hardware USB Serial (reserved - DO NOT reassign)
//   D2      : Green LED (SAFE)
//   D3      : Amber LED (WARNING / INIT / DEGRADED)
//   D4      : Red LED (DANGER / DEGRADED)
//   D5      : Optional piezo buzzer (active-HIGH)
//   D6      : HC-SR04 TRIG output
//   D7      : HC-SR04 ECHO input (5V compatible with Uno)
//   D8      : Optional manual test/acknowledge button (INPUT_PULLUP)
//   D9      : Servo signal PWM (Timer1 - external 5V power required!)
//   D10     : SoftwareSerial RX (from ESP32-CAM TX GPIO14, 3.3V)
//   D11     : SoftwareSerial TX (to ESP32-CAM RX GPIO13 via 5V->3.3V divider)
//   D12     : Optional dedicated door-lock indicator LED
//   D13     : Onboard LED (kept unused for safety-critical I/O)
//   A4/A5   : Hardware I2C (SDA/SCL) for SSD1306 OLED (0x3C)
// ----------------------------------------------------------------------------
constexpr uint8_t PIN_LED_SAFE             = 2;
constexpr uint8_t PIN_LED_WARN             = 3;
constexpr uint8_t PIN_LED_DANGER           = 4;
constexpr uint8_t PIN_BUZZER               = 5;
constexpr uint8_t PIN_ULTRASONIC_TRIG      = 6;
constexpr uint8_t PIN_ULTRASONIC_ECHO      = 7;
constexpr uint8_t PIN_TEST_BUTTON          = 8;
constexpr uint8_t PIN_DOOR_SERVO           = 9;
constexpr uint8_t PIN_CAM_UART_RX          = 10;
constexpr uint8_t PIN_CAM_UART_TX          = 11;
constexpr uint8_t PIN_LED_LOCKED           = 12;

// ----------------------------------------------------------------------------
// Peripheral Enable Flags
// ----------------------------------------------------------------------------
constexpr bool ENABLE_BUZZER               = false;  // Set true when an active buzzer is wired to D5
constexpr bool ENABLE_OLED_DISPLAY         = true;
constexpr bool ENABLE_WATCHDOG             = true;

// ----------------------------------------------------------------------------
// OLED Display Settings (SSD1306 128x64 I2C)
// ----------------------------------------------------------------------------
constexpr uint8_t  OLED_WIDTH              = 128;
constexpr uint8_t  OLED_HEIGHT             = 64;
constexpr int8_t   OLED_RESET_PIN          = -1;     // Shared reset with MCU
constexpr uint8_t  OLED_I2C_ADDRESS        = 0x3C;
constexpr uint32_t DISPLAY_REFRESH_MS      = 250UL;

// ----------------------------------------------------------------------------
// HC-SR04 Ultrasonic Sensor Parameters
// ----------------------------------------------------------------------------
constexpr uint32_t ULTRASONIC_INTERVAL_MS  = 60UL;     // >= 60 ms avoids acoustic cross-echo
constexpr uint32_t ULTRASONIC_TIMEOUT_US   = 30000UL;  // ~5.1 m echo wait cap (prevents stalls)
constexpr uint8_t  ULTRASONIC_WINDOW_SIZE  = 5;        // Median filter window (must be odd, <= 9)
constexpr float    ULTRASONIC_MIN_CM       = 2.0f;     // HC-SR04 blind zone floor
constexpr float    ULTRASONIC_MAX_CM       = 400.0f;   // HC-SR04 nominal upper range
constexpr uint8_t  MAX_INVALID_US_STREAK   = 3;        // Consecutive bad reads before fault

// ----------------------------------------------------------------------------
// Safety Decision Thresholds (Prototype Bench Scale - Configurable!)
//
// NOTE: Distances below are scaled for a tabletop / door-model prototype.
// Real automotive deployments require long-range radar/LiDAR/vision sensors
// calibrated in meters for actual traffic speeds.
// ----------------------------------------------------------------------------
constexpr float    DANGER_DISTANCE_CM      = 80.0f;
constexpr float    WARNING_DISTANCE_CM     = 180.0f;
constexpr float    SAFE_CLEAR_HYST_CM      = 20.0f;    // Clear at WARNING_DISTANCE_CM + 20 cm
constexpr float    APPROACH_WARN_CM_PER_S  = 20.0f;    // Closing speed trigger (cm/s)
constexpr float    APPROACH_ZONE_MARGIN_CM = 60.0f;    // Watch closing speed up to warn + margin
constexpr float    VISION_CONF_THRESHOLD   = 0.65f;    // Minimum classifier confidence [0.0..1.0]
constexpr uint16_t VISION_CONF_THRESH_X1K  = 650;      // Integer representation (conf * 1000)

// ----------------------------------------------------------------------------
// Timing & Fail-Safe Policy
// ----------------------------------------------------------------------------
constexpr uint32_t STARTUP_WARMUP_MS       = 500UL;    // Keep door restricted during initial check
constexpr uint32_t DANGER_HOLD_MS          = 2000UL;   // Minimum lock hold after danger clears (~2 s)
constexpr uint32_t WARN_TO_SAFE_DEBOUNCE_MS = 800UL;   // Dwell time before returning to SAFE
constexpr uint32_t COMM_TIMEOUT_MS         = 2500UL;   // Max silence from ESP32-CAM before fault
constexpr uint32_t CAM_PING_INTERVAL_MS    = 1500UL;   // Keep-alive PING interval (optional)
constexpr bool     DEGRADED_RESTRICT_DOOR  = true;     // Fail-safe: restrict door on sensor fault

// ----------------------------------------------------------------------------
// Servo Door-Lock Mechanism Parameters
//
// NOTE: 90 degrees is the configurable mechanical restriction angle for this
// prototype demonstration rig ONLY. It does NOT represent a universally safe
// door opening angle for real vehicles.
// ----------------------------------------------------------------------------
constexpr uint8_t  SERVO_ANGLE_UNLOCKED_DEG   = 0;
constexpr uint8_t  SERVO_ANGLE_RESTRICTED_DEG = 90;
constexpr uint8_t  SERVO_STEP_DEG             = 2;     // Degrees moved per non-blocking step
constexpr uint32_t SERVO_STEP_INTERVAL_MS     = 15UL;  // Delay between servo steps (~675 ms full sweep)
constexpr bool     SERVO_DETACH_WHEN_IDLE     = false; // Keep false to preserve lock holding torque

// ----------------------------------------------------------------------------
// Alert Indicator Timing (non-blocking blink intervals)
// ----------------------------------------------------------------------------
constexpr uint32_t LED_INIT_BLINK_MS       = 500UL;
constexpr uint32_t LED_WARN_BLINK_MS       = 250UL;
constexpr uint32_t LED_DANGER_BLINK_MS     = 100UL;
constexpr uint32_t LED_DEGRADED_BLINK_MS   = 400UL;

}  // namespace cfg
}  // namespace safeopen

#endif  // SAFEOPEN_ARDUINO_CONFIG_H

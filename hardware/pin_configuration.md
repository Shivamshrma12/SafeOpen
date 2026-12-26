# Pin Configuration Reference

All pin assignments are centralized in board-specific configuration headers so hardware changes never require editing driver logic:

- Arduino Uno: `firmware/arduino_controller/include/config.h`
- ESP32-CAM: `firmware/esp32_camera/include/config.h`

The two boards do **not** share GPIO numbering.

## Arduino Uno R3 (`ATmega328P`, 5 V Logic)

| Pin | Constant in `config.h` | Direction | Connected To | Notes / Timer Conflicts |
|---|---|---|---|---|
| `D0` | Hardware `RX` | Input | USB-Serial Bridge | Reserved for USB debug (`115200` baud) |
| `D1` | Hardware `TX` | Output | USB-Serial Bridge | Reserved for USB debug (`115200` baud) |
| `D2` | `PIN_LED_SAFE` | Output | Green LED + `220 Ω` | Solid ON in `SAFE` |
| `D3` | `PIN_LED_WARN` | Output | Amber LED + `220 Ω` | Blinks in `INIT`, `WARNING`, `DEGRADED` |
| `D4` | `PIN_LED_DANGER` | Output | Red LED + `220 Ω` | Rapid blink in `DANGER`; alternates in `DEGRADED` |
| `D5` | `PIN_BUZZER` | Output | Optional active buzzer | Disabled by default (`ENABLE_BUZZER = false`) |
| `D6` | `PIN_ULTRASONIC_TRIG` | Output | HC-SR04 `TRIG` | 10 µs pulse every `60 ms` |
| `D7` | `PIN_ULTRASONIC_ECHO` | Input | HC-SR04 `ECHO` | 5 V compatible; `pulseIn` timeout `30 ms` |
| `D8` | `PIN_TEST_BUTTON` | Input (`PULLUP`) | Optional push button | Active-LOW; reserved for bench testing |
| `D9` | `PIN_DOOR_SERVO` | Output (PWM) | Servo signal line | Uses `Timer1` via `Servo` library |
| `D10` | `PIN_CAM_UART_RX` | Input | ESP32-CAM `GPIO14` (TX) | `SoftwareSerial` RX (pin-change interrupt) |
| `D11` | `PIN_CAM_UART_TX` | Output | Divider → ESP32 `GPIO13` | `SoftwareSerial` TX (5 V → 3.3 V required) |
| `D12` | `PIN_LED_LOCKED` | Output | Blue LED + `220 Ω` | ON whenever door command is `LOCKED_RESTRICTED` |
| `D13` | — | Unused | Onboard LED | Intentionally left free (bootloader blinks `D13`) |
| `A4` | Hardware `SDA` | Bidir | SSD1306 OLED `SDA` | I2C address `0x3C` |
| `A5` | Hardware `SCL` | Output | SSD1306 OLED `SCL` | I2C address `0x3C` |

### Timer & Interrupt Check

- `Servo` uses `Timer1` (which disables `analogWrite()` on `D9` and `D10` only). `D10` is used as a `SoftwareSerial` digital input via pin-change interrupts, not PWM, so there is no pin conflict.
- `SoftwareSerial` briefly masks interrupts while receiving bytes. At `19200` baud, rare micro-jitter on servo pulses is possible while frames arrive; moving to a board with two hardware UARTs (e.g., Arduino Mega or ESP32) removes this limitation completely.

## ESP32-CAM AI-Thinker (`OV2640`, 3.3 V Logic)

| GPIO | Function / Constant | Status | Notes |
|---|---|---|---|
| `0` | `CAM_PIN_XCLK` | Camera | Also boot mode pin when flashing via `ESP32-CAM-MB` |
| `1` | `U0TXD` | USB / Debug | Connected to `ESP32-CAM-MB` CH340 |
| `3` | `U0RXD` | USB / Debug | Connected to `ESP32-CAM-MB` CH340 |
| `4` | `PIN_FLASH_LED` | Onboard Flash | Kept LOW (`ENABLE_FLASH_LED = false`) |
| `5` | `CAM_PIN_D0` (`Y2`) | Camera | OV2640 data bit 0 |
| `13` | `PIN_UART_RX` (`UART2`) | **Link RX** | Free when microSD slot is unused; **3.3 V max** |
| `14` | `PIN_UART_TX` (`UART2`) | **Link TX** | Free when microSD slot is unused |
| `18` | `CAM_PIN_D1` (`Y3`) | Camera | OV2640 data bit 1 |
| `19` | `CAM_PIN_D2` (`Y4`) | Camera | OV2640 data bit 2 |
| `21` | `CAM_PIN_D3` (`Y5`) | Camera | OV2640 data bit 3 |
| `22` | `CAM_PIN_PCLK` | Camera | OV2640 pixel clock |
| `23` | `CAM_PIN_HREF` | Camera | OV2640 horizontal reference |
| `25` | `CAM_PIN_VSYNC` | Camera | OV2640 vertical sync |
| `26` | `CAM_PIN_SIOD` (`SDA`) | Camera | OV2640 SCCB data |
| `27` | `CAM_PIN_SIOC` (`SCL`) | Camera | OV2640 SCCB clock |
| `32` | `CAM_PIN_PWDN` | Camera | OV2640 power down control |
| `33` | `PIN_STATUS_LED` | Onboard LED | Active-LOW red status indicator |
| `34` | `CAM_PIN_D6` (`Y8`) | Camera | Input-only pin |
| `35` | `CAM_PIN_D7` (`Y9`) | Camera | Input-only pin |
| `36` | `CAM_PIN_D4` (`Y6`) | Camera | Input-only pin |
| `39` | `CAM_PIN_D5` (`Y7`) | Camera | Input-only pin |

### Avoided Strapping Pins

`GPIO2`, `GPIO12`, and `GPIO15` are intentionally left unconnected to avoid boot failure, flash-voltage selection errors (`GPIO12`), or unwanted ROM boot output (`GPIO15`).

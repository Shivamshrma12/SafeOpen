# Inter-Controller Communication Protocol

SAFEOPEN uses a lightweight, checksummed ASCII UART protocol between the **ESP32-CAM vision module** and the **Arduino Uno safety controller**.

## Physical Layer

| Parameter | Value |
|---|---|
| Interface | Asynchronous UART (TTL) |
| Baud Rate | `19200` bps |
| Framing | `8N1` (8 data bits, no parity, 1 stop bit) |
| Flow Control | None |
| ESP32-CAM Pins | `UART2`: TX = `GPIO14` (3.3 V), RX = `GPIO13` (3.3 V) |
| Arduino Uno Pins | `SoftwareSerial`: RX = `D10` (5 V tolerant), TX = `D11` (5 V output) |
| Voltage Protection | **Mandatory** 5 V → 3.3 V divider (`1 kΩ` / `2 kΩ`) or level shifter on Arduino TX → ESP32-CAM RX |
| Reference Ground | Common `GND` tied between both boards |

### Why 19200 Baud?

Arduino Uno (`ATmega328P` at 16 MHz) reserves its single hardware UART (`D0`/`D1`) for USB serial debugging. The camera link uses `SoftwareSerial` on `D10`/`D11`. At `19200` baud, a typical 38-byte telemetry frame transmits in ~20 ms while keeping bit-timing margins far safer than `115200` baud.

## Frame Structure

All frames are newline-terminated (`\n`) ASCII strings inspired by NMEA-0183 framing:

```text
$<payload>*<XX>\n
```

- `$` — Start-of-frame delimiter. Receiving `$` resets the line buffer and discards any partial preceding garbage.
- `<payload>` — Comma-separated fields beginning with protocol prefix `SO`.
- `*` — Checksum delimiter.
- `<XX>` — Two-digit uppercase hexadecimal XOR-8 checksum computed over every byte strictly between `$` and `*`.
- `\n` — End-of-frame delimiter (`\r` is ignored if present).

## Checksum Algorithm

```c
uint8_t computeXorChecksum(const char* payload, uint16_t len) {
    uint8_t crc = 0;
    for (uint16_t i = 0; i < len; ++i) {
        crc ^= (uint8_t)payload[i];
    }
    return crc;
}
```

Any frame with a missing `*`, invalid hex digits, wrong length, extra commas, unknown prefix, or mismatched checksum is discarded and increments the diagnostic error counters (`checksumErrors` / `parseErrors`).

## Timing & Link Supervision

| Parameter | Default | Defined In |
|---|---|---|
| Telemetry frame rate (`DET`) | Every `250 ms` (4 Hz) | `firmware/esp32_camera/include/config.h` |
| Heartbeat frame rate (`HB`) | Every `1000 ms` (1 Hz) | `firmware/esp32_camera/include/config.h` |
| Keep-alive `PING` (Arduino → ESP32) | Every `1500 ms` | `firmware/arduino_controller/include/config.h` |
| Receiver timeout (`COMM_TIMEOUT_MS`) | `2500 ms` | `firmware/arduino_controller/include/config.h` |

When the Arduino receives no valid checksummed frame for `2500 ms`, `commTimedOut` becomes `true`. The safety decision engine transitions to `DEGRADED` (or retains `WARNING`/`DANGER` if proximity sensors detect a threat) and restricts the door under the fail-safe policy.

## Recovery Behavior

- Transient line noise corrupts only the affected frame; the next valid `$` delimiter re-synchronizes the parser cleanly.
- If the ESP32-CAM resets or restarts, the startup heartbeat clears the timeout immediately once a valid checksummed frame arrives.
- The Arduino parser uses a fixed `96`-byte stack buffer and zero heap allocation to avoid memory fragmentation on `ATmega328P`.

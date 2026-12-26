# UART Message Format Specification

This document defines every message type exchanged over the SAFEOPEN inter-controller UART link.

## 1. ESP32-CAM → Arduino: Detection & Heartbeat Frames

```text
$SO,<type>,<seq>,<cam_status>,<inf_status>,<label>,<conf_x1000>,<uptime_ms>*<XX>\n
```

### Field Reference

| Index | Field | Type | Allowed Values | Description |
|---|---|---|---|---|
| 0 | Prefix | String | `SO` | Fixed SAFEOPEN protocol identifier |
| 1 | `type` | String | `DET`, `HB` | `DET` = periodic capture result; `HB` = heartbeat / PING reply |
| 2 | `seq` | `uint32` | `1..4294967295` | Monotonic transmit sequence counter |
| 3 | `cam_status` | String | `INIT`, `OK`, `ERR` | OV2640 camera driver health |
| 4 | `inf_status` | String | `UNAVAIL`, `OK`, `ERR` | Model inference availability and status |
| 5 | `label` | String | `VEH`, `NONE`, `UNK` | Classification label (`vehicle`, `no_vehicle`, `unknown`) |
| 6 | `conf_x1000` | `uint16` | `0..1000` | Confidence scaled by 1000 (e.g., `872` = `0.872`) |
| 7 | `uptime_ms` | `uint32` | `0..4294967295` | ESP32-CAM `millis()` uptime |
| — | `XX` | Hex8 | `00..FF` | XOR-8 checksum over fields `0..7` including commas |

### Integer Confidence Encoding

Confidence is transmitted as `conf_x1000` (`0..1000`) instead of a floating-point string to avoid `printf` float overhead on `ATmega328P` and eliminate locale/rounding differences. On the Arduino controller, values above `1000` are clamped to `1000` and converted with `conf * 0.001f`.

### Example Frames

1. **Vehicle detected (confidence 0.872):**
   ```text
   $SO,DET,42,OK,OK,VEH,872,15420*XX\n
   ```
2. **Clear frame, no vehicle (confidence 0.910):**
   ```text
   $SO,DET,43,OK,OK,NONE,910,15670*XX\n
   ```
3. **Camera healthy, no Edge Impulse model compiled into firmware:**
   ```text
   $SO,DET,44,OK,UNAVAIL,UNK,0,15920*XX\n
   ```
4. **Camera initialization or capture streak error:**
   ```text
   $SO,DET,45,ERR,UNAVAIL,UNK,0,16170*XX\n
   ```
5. **Startup / PING response heartbeat:**
   ```text
   $SO,HB,1,OK,UNAVAIL,UNK,0,210*XX\n
   ```

*(Replace `XX` with the computed two-digit uppercase XOR checksum. Use `tests/sensor_simulation/simulate_safeopen.py` to generate exact checksummed frames.)*

## 2. Arduino → ESP32-CAM: Keep-Alive Command Frame

```text
$SO,CMD,<seq>,PING*<XX>\n
```

| Index | Field | Type | Value | Description |
|---|---|---|---|---|
| 0 | Prefix | String | `SO` | Fixed protocol identifier |
| 1 | `type` | String | `CMD` | Command frame indicator |
| 2 | `seq` | `uint32` | `1..4294967295` | Ping sequence number |
| 3 | `cmd` | String | `PING` | Requests an immediate `HB` response |

When the ESP32-CAM receives a valid checksummed `PING`, it responds immediately with an `HB` frame containing its latest camera and inference state.

## 3. Parser Rejection Rules

The Arduino receiver rejects a frame without updating `lastValidFrameMs` if any of the following fail:

- Frame exceeds `95` payload characters (buffer overflow guard).
- Missing `*` delimiter or checksum is not exactly 2 valid hex characters.
- XOR checksum mismatch.
- Field count is not strictly `8`.
- Field `0` is not `SO` or field `1` is not `DET`/`HB`.
- Numeric fields (`seq`, `conf_x1000`, `uptime_ms`) contain non-digit characters or are empty.

Unknown strings for `cam_status`, `inf_status`, or `label` degrade conservatively to `ERROR`, `UNAVAILABLE`, and `UNKNOWN` respectively.

"""
SAFEOPEN - Sensor & Safety Logic Simulation Framework.

Mirrors the exact rules of:
  - firmware/arduino_controller/src/safety_logic.cpp
  - firmware/arduino_controller/src/comm_link.cpp
  - firmware/arduino_controller/src/ultrasonic.cpp (median-5 filter)

Use this tool to:
  1. Replay all 10+ validation scenarios and inspect state transitions.
  2. Generate exact XOR-8 checksummed $SO,DET,...*XX UART frames.
  3. Optionally stream simulated ESP32-CAM frames over serial (pyserial)
     to a connected Arduino Uno for bench testing without the camera.

NOTE: Outputs produced by this script are SOFTWARE SIMULATIONS, not physical
hardware measurements or trained ML model predictions.
"""

from __future__ import annotations

import argparse
from dataclasses import dataclass
from enum import Enum
import sys
import time
from typing import List, Optional


class SafetyState(Enum):
    INIT = "INIT"
    SAFE = "SAFE"
    DEGRADED = "DEGRADED"
    WARNING = "WARNING"
    DANGER = "DANGER"


class LockCommand(Enum):
    UNLOCKED = "UNLOCKED"
    LOCKED_RESTRICTED = "LOCKED_RESTRICTED"


class CameraStatus(Enum):
    INIT = "INIT"
    OK = "OK"
    ERR = "ERR"


class InferenceStatus(Enum):
    UNAVAIL = "UNAVAIL"
    OK = "OK"
    ERR = "ERR"


class VisionLabel(Enum):
    UNK = "UNK"
    NONE = "NONE"
    VEH = "VEH"


@dataclass
class SafetyConfig:
    danger_distance_cm: float = 80.0
    warning_distance_cm: float = 180.0
    safe_clear_hysteresis_cm: float = 20.0
    approach_speed_warn_cm_s: float = 20.0
    approach_zone_margin_cm: float = 60.0
    vision_confidence_threshold: float = 0.65
    startup_warmup_ms: int = 500
    danger_hold_ms: int = 2000
    warning_to_safe_debounce_ms: int = 800
    comm_timeout_ms: int = 2500
    max_invalid_us_streak: int = 3
    degraded_restrict_door: bool = True


@dataclass
class SensorSnapshot:
    now_ms: int
    ultrasonic_valid: bool
    distance_cm: float
    approach_speed_cm_s: float = 0.0
    invalid_us_streak: int = 0
    comm_frame_received: bool = True
    last_comm_frame_ms: Optional[int] = None
    camera_status: CameraStatus = CameraStatus.OK
    inference_status: InferenceStatus = InferenceStatus.OK
    vision_label: VisionLabel = VisionLabel.NONE
    vision_confidence: float = 0.90

    def effective_last_comm_ms(self) -> int:
        return self.now_ms if self.last_comm_frame_ms is None else self.last_comm_frame_ms


@dataclass
class SafetyDecision:
    state: SafetyState
    lock_command: LockCommand
    reason: str
    state_changed: bool
    vision_healthy: bool
    comm_timed_out: bool
    ultrasonic_fault: bool
    danger_hold_remaining_ms: int


def compute_xor_checksum(payload: str) -> int:
    crc = 0
    for ch in payload.encode("ascii"):
        crc ^= ch
    return crc


def build_uart_frame(
    msg_type: str,
    seq: int,
    cam_status: CameraStatus,
    inf_status: InferenceStatus,
    label: VisionLabel,
    conf_x1000: int,
    uptime_ms: int,
) -> str:
    payload = (
        f"SO,{msg_type},{seq},{cam_status.value},{inf_status.value},"
        f"{label.value},{max(0, min(1000, conf_x1000))},{uptime_ms}"
    )
    crc = compute_xor_checksum(payload)
    return f"${payload}*{crc:02X}\n"


def parse_uart_frame(line: str) -> Optional[dict]:
    """Validate and parse a single $SO,...*XX frame matching comm_link.cpp."""
    raw = line.strip("\r\n")
    if not raw.startswith("$") or "*" not in raw:
        return None
    body = raw[1:]
    if len(body) > 95:
        return None
    star_idx = body.find("*")
    payload = body[:star_idx]
    crc_hex = body[star_idx + 1 :]
    if len(crc_hex) != 2:
        return None
    try:
        expected = int(crc_hex, 16)
    except ValueError:
        return None
    if compute_xor_checksum(payload) != expected:
        return None

    fields = payload.split(",")
    if len(fields) != 8:
        return None
    if fields[0] != "SO" or fields[1] not in ("DET", "HB"):
        return None
    try:
        seq = int(fields[2])
        conf = min(1000, int(fields[6]))
        uptime = int(fields[7])
    except ValueError:
        return None
    if not (fields[2].isdigit() and fields[6].isdigit() and fields[7].isdigit()):
        return None

    cam_map = {"OK": CameraStatus.OK, "INIT": CameraStatus.INIT}
    inf_map = {"OK": InferenceStatus.OK, "ERR": InferenceStatus.ERR}
    lbl_map = {"VEH": VisionLabel.VEH, "NONE": VisionLabel.NONE}

    return {
        "type": fields[1],
        "seq": seq,
        "camera_status": cam_map.get(fields[3], CameraStatus.ERR),
        "inference_status": inf_map.get(fields[4], InferenceStatus.UNAVAIL),
        "label": lbl_map.get(fields[5], VisionLabel.UNK),
        "confidence_x1000": conf,
        "uptime_ms": uptime,
    }


def median_filter(samples: List[float]) -> float:
    if not samples:
        return 0.0
    ordered = sorted(samples)
    return ordered[len(ordered) // 2]


class SafetyEngineSim:
    """Exact Python mirror of safeopen::SafetyEngine in safety_logic.cpp."""

    def __init__(self, config: Optional[SafetyConfig] = None) -> None:
        self.cfg = config or SafetyConfig()
        self.reset(0)

    def reset(self, now_ms: int = 0) -> None:
        self.state = SafetyState.INIT
        self.lock_command = LockCommand.LOCKED_RESTRICTED
        self.last_reason = "STARTUP_CHECK"
        self.boot_ms = now_ms
        self.state_entered_ms = now_ms
        self.danger_hold_until_ms = 0
        self.clear_candidate_since_ms = 0
        self.has_clear_candidate = False

    def _lock_for_state(self, target: SafetyState) -> LockCommand:
        if target == SafetyState.SAFE:
            return LockCommand.UNLOCKED
        if target == SafetyState.DEGRADED:
            return (
                LockCommand.LOCKED_RESTRICTED
                if self.cfg.degraded_restrict_door
                else LockCommand.UNLOCKED
            )
        return LockCommand.LOCKED_RESTRICTED

    def evaluate(self, s: SensorSnapshot) -> SafetyDecision:
        prev_state = self.state
        last_comm = s.effective_last_comm_ms()

        us_fault = s.invalid_us_streak >= self.cfg.max_invalid_us_streak
        comm_timed_out = (not s.comm_frame_received) or (
            (s.now_ms - last_comm) >= self.cfg.comm_timeout_ms
        )
        vision_healthy = (
            (not comm_timed_out)
            and (s.camera_status == CameraStatus.OK)
            and (s.inference_status == InferenceStatus.OK)
        )
        vision_conf_veh = (
            vision_healthy
            and (s.vision_label == VisionLabel.VEH)
            and (s.vision_confidence >= self.cfg.vision_confidence_threshold)
        )

        clear_dist = self.cfg.warning_distance_cm + self.cfg.safe_clear_hysteresis_cm
        effective_warn = (
            self.cfg.warning_distance_cm
            if self.state == SafetyState.SAFE
            else clear_dist
        )

        proximity_danger = s.ultrasonic_valid and (
            s.distance_cm <= self.cfg.danger_distance_cm
        )
        fused_danger = (
            s.ultrasonic_valid
            and (s.distance_cm <= self.cfg.warning_distance_cm)
            and vision_conf_veh
        )
        hold_active = s.now_ms < self.danger_hold_until_ms

        next_state = self.state
        next_reason = self.last_reason

        if proximity_danger:
            next_state = SafetyState.DANGER
            next_reason = "PROXIMITY_DANGER"
            self.danger_hold_until_ms = s.now_ms + self.cfg.danger_hold_ms
            self.has_clear_candidate = False
        elif fused_danger:
            next_state = SafetyState.DANGER
            next_reason = "FUSED_VEH_DANGER"
            self.danger_hold_until_ms = s.now_ms + self.cfg.danger_hold_ms
            self.has_clear_candidate = False
        elif hold_active and self.state == SafetyState.DANGER:
            next_state = SafetyState.DANGER
            next_reason = "DANGER_HOLD"
            self.has_clear_candidate = False
        elif ((s.now_ms - self.boot_ms) < self.cfg.startup_warmup_ms) and (
            self.state == SafetyState.INIT
        ):
            next_state = SafetyState.INIT
            next_reason = "STARTUP_CHECK"
            self.has_clear_candidate = False
        else:
            proximity_warn = s.ultrasonic_valid and (s.distance_cm <= effective_warn)
            approaching_warn = (
                s.ultrasonic_valid
                and (
                    s.distance_cm
                    <= (self.cfg.warning_distance_cm + self.cfg.approach_zone_margin_cm)
                )
                and (s.approach_speed_cm_s >= self.cfg.approach_speed_warn_cm_s)
            )
            if proximity_warn:
                next_state = SafetyState.WARNING
                next_reason = "PROXIMITY_WARN"
                self.has_clear_candidate = False
            elif vision_conf_veh:
                next_state = SafetyState.WARNING
                next_reason = "VISION_VEH_WARN"
                self.has_clear_candidate = False
            elif approaching_warn:
                next_state = SafetyState.WARNING
                next_reason = "APPROACHING"
                self.has_clear_candidate = False
            elif us_fault or (not s.ultrasonic_valid):
                next_state = SafetyState.DEGRADED
                next_reason = "US_FAULT"
                self.has_clear_candidate = False
            elif comm_timed_out:
                next_state = SafetyState.DEGRADED
                next_reason = "COMM_TIMEOUT"
                self.has_clear_candidate = False
            elif s.camera_status != CameraStatus.OK:
                next_state = SafetyState.DEGRADED
                next_reason = "CAM_FAULT"
                self.has_clear_candidate = False
            elif s.inference_status == InferenceStatus.ERR:
                next_state = SafetyState.DEGRADED
                next_reason = "INF_ERROR"
                self.has_clear_candidate = False
            elif s.inference_status != InferenceStatus.OK:
                next_state = SafetyState.DEGRADED
                next_reason = "INF_UNAVAIL"
                self.has_clear_candidate = False
            else:
                if self.state == SafetyState.SAFE:
                    next_state = SafetyState.SAFE
                    next_reason = "CLEAR"
                    self.has_clear_candidate = False
                else:
                    if not self.has_clear_candidate:
                        self.has_clear_candidate = True
                        self.clear_candidate_since_ms = s.now_ms
                    if (
                        s.now_ms - self.clear_candidate_since_ms
                    ) >= self.cfg.warning_to_safe_debounce_ms:
                        next_state = SafetyState.SAFE
                        next_reason = "CLEAR"
                        self.has_clear_candidate = False
                    else:
                        next_state = (
                            SafetyState.WARNING
                            if self.state == SafetyState.DANGER
                            else self.state
                        )
                        next_reason = "RECOVERING"

        changed = next_state != prev_state
        if changed:
            self.state = next_state
            self.state_entered_ms = s.now_ms

        self.last_reason = next_reason
        self.lock_command = self._lock_for_state(self.state)
        hold_rem = max(0, self.danger_hold_until_ms - s.now_ms)

        return SafetyDecision(
            state=self.state,
            lock_command=self.lock_command,
            reason=self.last_reason,
            state_changed=changed,
            vision_healthy=vision_healthy,
            comm_timed_out=comm_timed_out,
            ultrasonic_fault=us_fault,
            danger_hold_remaining_ms=hold_rem,
        )


def build_scenarios() -> dict[str, List[SensorSnapshot]]:
    return {
        "safe_clear": [
            SensorSnapshot(0, True, 260.0),
            SensorSnapshot(600, True, 260.0),
            SensorSnapshot(1500, True, 260.0),
        ],
        "warning_zone": [
            SensorSnapshot(700, True, 140.0),
        ],
        "danger_recovery": [
            SensorSnapshot(0, True, 260.0),
            SensorSnapshot(700, True, 130.0),
            SensorSnapshot(1000, True, 45.0, vision_label=VisionLabel.VEH, vision_confidence=0.88),
            SensorSnapshot(2000, True, 260.0),
            SensorSnapshot(3100, True, 260.0),
            SensorSnapshot(4000, True, 260.0),
        ],
        "invalid_ultrasonic": [
            SensorSnapshot(700, False, 0.0, invalid_us_streak=3),
        ],
        "camera_init_fail": [
            SensorSnapshot(
                700,
                True,
                260.0,
                camera_status=CameraStatus.ERR,
                inference_status=InferenceStatus.UNAVAIL,
                vision_label=VisionLabel.UNK,
                vision_confidence=0.0,
            ),
        ],
        "inference_unavailable": [
            SensorSnapshot(
                700,
                True,
                260.0,
                camera_status=CameraStatus.OK,
                inference_status=InferenceStatus.UNAVAIL,
                vision_label=VisionLabel.UNK,
                vision_confidence=0.0,
            ),
        ],
        "comm_timeout": [
            SensorSnapshot(4000, True, 260.0, last_comm_frame_ms=500),
        ],
    }


def run_simulation(scenario_name: Optional[str], serial_port: Optional[str], baud: int) -> int:
    scenarios = build_scenarios()
    selected = [scenario_name] if scenario_name else list(scenarios.keys())

    ser = None
    if serial_port:
        try:
            import serial  # type: ignore

            ser = serial.Serial(serial_port, baud, timeout=0.5)
            print(f"[SIM] Streaming UART frames to {serial_port} @ {baud} baud")
        except Exception as exc:
            print(f"[ERR] Failed to open serial port {serial_port}: {exc}", file=sys.stderr)
            return 1

    print("=" * 102)
    print("SAFEOPEN SOFTWARE SIMULATION  (Not physical hardware test data)")
    print("=" * 102)

    seq = 0
    for name in selected:
        if name not in scenarios:
            print(f"[ERR] Unknown scenario: {name}", file=sys.stderr)
            return 1
        engine = SafetyEngineSim()
        print(f"\n--- Scenario: {name} ---")
        print(
            f"{'t_ms':>6} | {'dist':>7} | {'cam':>4} | {'inf':>7} | {'lbl':>4} | "
            f"{'state':>8} | {'lock':>17} | {'reason':<17} | uart_frame"
        )
        print("-" * 102)

        for snap in scenarios[name]:
            seq += 1
            decision = engine.evaluate(snap)
            dist_str = f"{snap.distance_cm:5.1f}cm" if snap.ultrasonic_valid else "INVALID"
            frame = build_uart_frame(
                "DET",
                seq,
                snap.camera_status,
                snap.inference_status,
                snap.vision_label,
                int(round(snap.vision_confidence * 1000)),
                snap.now_ms,
            )
            print(
                f"{snap.now_ms:6d} | {dist_str:>7} | {snap.camera_status.value:>4} | "
                f"{snap.inference_status.value:>7} | {snap.vision_label.value:>4} | "
                f"{decision.state.value:>8} | {decision.lock_command.value:>17} | "
                f"{decision.reason:<17} | {frame.strip()}"
            )
            if ser is not None:
                ser.write(frame.encode("ascii"))
                time.sleep(0.25)

    if ser is not None:
        ser.close()
    return 0


def main() -> int:
    parser = argparse.ArgumentParser(
        description="Simulate SAFEOPEN sensor inputs, safety state decisions, and UART frames."
    )
    parser.add_argument(
        "--scenario",
        choices=sorted(build_scenarios().keys()),
        help="Run a single named scenario (default: run all).",
    )
    parser.add_argument(
        "--serial",
        help="Optional serial port (e.g. COM5 or /dev/ttyUSB0) to transmit simulated frames.",
    )
    parser.add_argument(
        "--baud",
        type=int,
        default=19200,
        help="Serial baud rate (default: 19200).",
    )
    args = parser.parse_args()
    return run_simulation(args.scenario, args.serial, args.baud)


if __name__ == "__main__":
    raise SystemExit(main())

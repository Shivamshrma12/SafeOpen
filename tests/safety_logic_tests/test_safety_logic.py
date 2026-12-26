"""
Automated pytest suite for SAFEOPEN safety decision engine, UART protocol
parser, and ultrasonic median filter.

Covers all 10 required scenarios plus protocol error handling.
NOTE: Verifies software logic parity only; physical hardware testing is still
required once boards are assembled.
"""

from pathlib import Path
import sys

SIM_DIR = Path(__file__).resolve().parent.parent / "sensor_simulation"
sys.path.insert(0, str(SIM_DIR))

from simulate_safeopen import (  # noqa: E402
    CameraStatus,
    InferenceStatus,
    LockCommand,
    SafetyEngineSim,
    SafetyState,
    SensorSnapshot,
    VisionLabel,
    build_uart_frame,
    compute_xor_checksum,
    median_filter,
    parse_uart_frame,
)


def _healthy(now_ms: int, dist_cm: float) -> SensorSnapshot:
    return SensorSnapshot(
        now_ms=now_ms,
        ultrasonic_valid=True,
        distance_cm=dist_cm,
        approach_speed_cm_s=0.0,
        invalid_us_streak=0,
        comm_frame_received=True,
        last_comm_frame_ms=now_ms,
        camera_status=CameraStatus.OK,
        inference_status=InferenceStatus.OK,
        vision_label=VisionLabel.NONE,
        vision_confidence=0.92,
    )


def test_01_no_vehicle_detected_unlocks_after_warmup_and_debounce() -> None:
    eng = SafetyEngineSim()
    d = eng.evaluate(_healthy(600, 260.0))
    assert d.state == SafetyState.INIT
    assert d.lock_command == LockCommand.LOCKED_RESTRICTED

    d = eng.evaluate(_healthy(1450, 260.0))
    assert d.state == SafetyState.SAFE
    assert d.lock_command == LockCommand.UNLOCKED
    assert d.reason == "CLEAR"


def test_02_vehicle_at_safe_distance_respects_confidence_threshold() -> None:
    eng = SafetyEngineSim()
    # High-confidence vehicle still triggers WARNING for caution
    s_high = _healthy(700, 250.0)
    s_high.vision_label = VisionLabel.VEH
    s_high.vision_confidence = 0.85
    d = eng.evaluate(s_high)
    assert d.state == SafetyState.WARNING
    assert d.lock_command == LockCommand.LOCKED_RESTRICTED
    assert d.reason == "VISION_VEH_WARN"

    # Low-confidence noise below 0.65 does not cause false lock
    eng.reset(0)
    s_low = _healthy(600, 250.0)
    s_low.vision_label = VisionLabel.VEH
    s_low.vision_confidence = 0.40
    eng.evaluate(s_low)
    s_low.now_ms = 1500
    s_low.last_comm_frame_ms = 1500
    d = eng.evaluate(s_low)
    assert d.state == SafetyState.SAFE
    assert d.lock_command == LockCommand.UNLOCKED


def test_03_vehicle_within_warning_distance() -> None:
    eng = SafetyEngineSim()
    d = eng.evaluate(_healthy(700, 140.0))
    assert d.state == SafetyState.WARNING
    assert d.lock_command == LockCommand.LOCKED_RESTRICTED
    assert d.reason == "PROXIMITY_WARN"


def test_04_vehicle_within_danger_distance_and_fused_escalation() -> None:
    eng = SafetyEngineSim()
    # Direct ultrasonic danger overrides startup warmup immediately
    d = eng.evaluate(_healthy(200, 50.0))
    assert d.state == SafetyState.DANGER
    assert d.lock_command == LockCommand.LOCKED_RESTRICTED
    assert d.reason == "PROXIMITY_DANGER"

    # Warning-zone ultrasonic + confident VEH fuses into DANGER
    eng.reset(0)
    s = _healthy(700, 150.0)
    s.vision_label = VisionLabel.VEH
    s.vision_confidence = 0.80
    d = eng.evaluate(s)
    assert d.state == SafetyState.DANGER
    assert d.lock_command == LockCommand.LOCKED_RESTRICTED
    assert d.reason == "FUSED_VEH_DANGER"


def test_05_invalid_ultrasonic_reading_fails_safe() -> None:
    eng = SafetyEngineSim()
    s = _healthy(700, 0.0)
    s.ultrasonic_valid = False
    s.invalid_us_streak = 3
    d = eng.evaluate(s)
    assert d.state == SafetyState.DEGRADED
    assert d.ultrasonic_fault is True
    assert d.lock_command == LockCommand.LOCKED_RESTRICTED
    assert d.reason == "US_FAULT"


def test_06_camera_initialization_failure_fails_safe() -> None:
    eng = SafetyEngineSim()
    s = _healthy(700, 260.0)
    s.camera_status = CameraStatus.ERR
    s.inference_status = InferenceStatus.UNAVAIL
    s.vision_label = VisionLabel.UNK
    s.vision_confidence = 0.0
    d = eng.evaluate(s)
    assert d.state == SafetyState.DEGRADED
    assert d.lock_command == LockCommand.LOCKED_RESTRICTED
    assert d.reason == "CAM_FAULT"


def test_07_camera_inference_unavailable_fails_safe() -> None:
    eng = SafetyEngineSim()
    s = _healthy(700, 260.0)
    s.camera_status = CameraStatus.OK
    s.inference_status = InferenceStatus.UNAVAIL
    s.vision_label = VisionLabel.UNK
    s.vision_confidence = 0.0
    d = eng.evaluate(s)
    assert d.state == SafetyState.DEGRADED
    assert d.lock_command == LockCommand.LOCKED_RESTRICTED
    assert d.reason == "INF_UNAVAIL"


def test_08_communication_failure_timeout_fails_safe() -> None:
    eng = SafetyEngineSim()
    s = _healthy(5000, 260.0)
    s.last_comm_frame_ms = 1000  # 4000 ms silence > 2500 ms limit
    d = eng.evaluate(s)
    assert d.state == SafetyState.DEGRADED
    assert d.comm_timed_out is True
    assert d.lock_command == LockCommand.LOCKED_RESTRICTED
    assert d.reason == "COMM_TIMEOUT"


def test_09_recovery_after_danger_clears_enforces_hold_and_debounce() -> None:
    eng = SafetyEngineSim()
    d = eng.evaluate(_healthy(1000, 45.0))
    assert d.state == SafetyState.DANGER

    # Still within 2000 ms lock hold at t=2000
    d = eng.evaluate(_healthy(2000, 260.0))
    assert d.state == SafetyState.DANGER
    assert d.reason == "DANGER_HOLD"
    assert d.danger_hold_remaining_ms == 1000

    # Hold elapsed at t=3100 -> enters recovery debounce (still restricted)
    d = eng.evaluate(_healthy(3100, 260.0))
    assert d.state == SafetyState.WARNING
    assert d.reason == "RECOVERING"
    assert d.lock_command == LockCommand.LOCKED_RESTRICTED

    # Debounce elapsed at t=3950 -> unlocks cleanly
    d = eng.evaluate(_healthy(3950, 260.0))
    assert d.state == SafetyState.SAFE
    assert d.lock_command == LockCommand.UNLOCKED
    assert d.reason == "CLEAR"


def test_10_door_lock_state_transitions_hysteresis_and_approach_speed() -> None:
    eng = SafetyEngineSim()
    # Enter WARNING at 170 cm
    d1 = eng.evaluate(_healthy(700, 170.0))
    assert d1.state == SafetyState.WARNING
    assert d1.lock_command == LockCommand.LOCKED_RESTRICTED

    # 190 cm lies inside 180..200 cm hysteresis band -> must stay WARNING
    d2 = eng.evaluate(_healthy(900, 190.0))
    assert d2.state == SafetyState.WARNING
    assert d2.lock_command == LockCommand.LOCKED_RESTRICTED

    # Fast approaching object at 220 cm triggers WARNING
    eng.reset(0)
    s = _healthy(1500, 220.0)
    s.approach_speed_cm_s = 35.0
    d3 = eng.evaluate(s)
    assert d3.state == SafetyState.WARNING
    assert d3.reason == "APPROACHING"


def test_11_uart_protocol_framing_and_checksum_validation() -> None:
    frame = build_uart_frame(
        "DET", 42, CameraStatus.OK, InferenceStatus.OK, VisionLabel.VEH, 872, 15420
    )
    parsed = parse_uart_frame(frame)
    assert parsed is not None
    assert parsed["seq"] == 42
    assert parsed["label"] == VisionLabel.VEH
    assert parsed["confidence_x1000"] == 872

    # Corrupted checksum rejected
    assert parse_uart_frame("$SO,DET,42,OK,OK,VEH,872,15420*00\n") is None
    # Malformed field count rejected
    bad_payload = "SO,DET,42,OK"
    bad_crc = compute_xor_checksum(bad_payload)
    assert parse_uart_frame(f"${bad_payload}*{bad_crc:02X}\n") is None


def test_12_ultrasonic_median_filter_rejects_spike() -> None:
    assert median_filter([250.0, 248.0, 12.0, 251.0, 249.0]) == 249.0
    assert median_filter([100.0]) == 100.0

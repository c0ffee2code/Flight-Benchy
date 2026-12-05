"""The preflight sweep check on synthetic sweeps: a good one, a flipped IMU sign, swapped motors, misaligned clocks."""
import copy
import math
import sys
from pathlib import Path

import pytest

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "pipelines" / "flight-runner" / "scripts"))

import preflight_check  # noqa: E402

LINE_HIGH_MS = 50_000
ARM_MS = 2500
SPINUP_MS = 1000
PUSH_MS = 3000
MOVE_MS = 800                 # the lever's travel from one end to the other, early in the push
NEG_END_DEG = -45.0
SWEEP_ORDER = (2, 1, 4, 3)    # motor numbers, as preflight_sweep.py runs them


def end_angle(motor, start_angle, swapped):
    sign = preflight_check.MOTOR_END_SIGN[motor]
    if swapped and motor in (1, 2):
        sign = -sign
    return start_angle if sign > 0 else NEG_END_DEG


def build_phases():
    phases, t = [], LINE_HIGH_MS + ARM_MS
    for i, motor in enumerate(SWEEP_ORDER):
        phases.append({"phase": i, "motor": motor, "start_ms": t, "end_ms": t + SPINUP_MS + PUSH_MS})
        t += SPINUP_MS + PUSH_MS
    return phases


def lever_angle(t_ms, phases, start_angle, swapped):
    """Rest at the start angle; each push moves the lever with a cosine profile to its end."""
    angle = start_angle
    for p in phases:
        move_start = p["start_ms"] + SPINUP_MS
        target = end_angle(p["motor"], start_angle, swapped)
        if t_ms < move_start:
            return angle
        if t_ms < move_start + MOVE_MS:
            f = (1 - math.cos(math.pi * (t_ms - move_start) / MOVE_MS)) / 2
            return angle + (target - angle) * f
        angle = target
    return angle


def sweep(cfg, imu_invert_wrong=False, swapped=False, encoder_offset_ms=0.0):
    """(sweep console text, encoder stream text) for a lever obeying the config's sign contract."""
    start_angle = cfg["bench"]["start_angle_deg"]
    phases = build_phases()
    last = phases[-1]["end_ms"]
    imu_sign = -1 if cfg["vehicle"]["sensor_orientation"]["imu_invert"] else 1
    if imu_invert_wrong:
        imu_sign = -imu_sign
    gyro_sign = cfg["vehicle"]["signs"]["gyro_sign"]

    lines = [f"PREFLIGHT line_high_ticks_ms={LINE_HIGH_MS} arm_ms={ARM_MS} samples=0 overflow=0"]
    lines += [f"PHASE {p['phase']} motor={p['motor']} start_ms={p['start_ms']} end_ms={p['end_ms']}" for p in phases]
    t = phases[0]["start_ms"]
    while t <= last:
        phi = lever_angle(t, phases, start_angle, swapped)
        phi_dot = (lever_angle(t + 1, phases, start_angle, swapped) - lever_angle(t - 1, phases, start_angle, swapped)) / 0.002
        # The IMU reports what the contract makes the controller see: imu_roll = phi, gyro_x = -phi_dot
        half = math.radians(imu_sign * phi) / 2
        gx = math.radians(-phi_dot / (gyro_sign * imu_sign))
        lines.append(f"S {t} 0 {math.cos(half):.6f} {math.sin(half):.6f} {gx:.6f}")
        t += 10
    lines.append("Done")

    encoder = cfg["bench"]["encoder"]
    enc_sign = -1 if encoder["invert"] else 1
    stream = ["OKSTART sda=0 scl=1 sync_pin=15 period_us=5000"]
    n = 0
    t_us = 0
    while LINE_HIGH_MS + t_us / 1000 <= last + 500:
        phi = lever_angle(LINE_HIGH_MS + t_us / 1000 - encoder_offset_ms, phases, start_angle, swapped)
        raw = (encoder["axis_center"] + round(enc_sign * phi / preflight_check.encoder_stream.DEG_PER_STEP)) % 4096
        stream.append(f"E {n} {t_us} {raw}")
        n += 1
        t_us += 5000
    stream.append(f"END samples={n} missed=0 reason=ended")
    return "\n".join(lines) + "\n", "\n".join(stream) + "\n"


def statuses(summary):
    return {c["name"]: c["status"] for c in summary["checks"]}


def test_good_sweep_passes(cfg):
    summary, imu_csv, enc_csv = preflight_check.check(*sweep(cfg), cfg)
    assert summary["status"] == "pass", summary["checks"]
    assert statuses(summary)["imu-enc-lag"] == "PASS"
    assert imu_csv.startswith("T_MS,PHASE,IMU_ROLL")
    assert enc_csv.startswith("INDEX,T_MS")


def test_flipped_imu_sign_fails(cfg):
    summary, _, _ = preflight_check.check(*sweep(cfg, imu_invert_wrong=True), cfg)
    s = statuses(summary)
    assert s["imu-enc-position-agreement"] == "FAIL"
    assert s["gyro-rate-sign"] == "FAIL"
    assert summary["status"] == "fail"


def test_swapped_motors_fail_their_end_check(cfg):
    summary, _, _ = preflight_check.check(*sweep(cfg, swapped=True), cfg)
    s = statuses(summary)
    assert s["motor-end-M1"] == "FAIL"
    assert s["motor-end-M2"] == "FAIL"
    assert s["motor-end-M3"] == "PASS"


def test_misaligned_clocks_warn_with_the_lag(cfg):
    summary, _, _ = preflight_check.check(*sweep(cfg, encoder_offset_ms=100.0), cfg)
    lag = next(c for c in summary["checks"] if c["name"] == "imu-enc-lag")
    assert lag["status"] == "WARN"
    assert lag["value"] == pytest.approx(-100.0, abs=preflight_check.LAG_GRID_MS)


def test_incomplete_recording_fails(cfg):
    text, stream = sweep(cfg)
    stream = stream.replace("reason=ended", "reason=timeout: the start line stayed high")
    summary, _, _ = preflight_check.check(text, stream, cfg)
    assert "encoder-recording" in summary["failed"]


def test_lever_not_back_at_start_fails(cfg):
    cfg = copy.deepcopy(cfg)
    text, stream = sweep(cfg)
    cfg["bench"]["start_angle_deg"] = cfg["bench"]["start_angle_deg"] + 2 * preflight_check.bench_contracts.START_TOLERANCE_DEG
    summary, _, _ = preflight_check.check(text, stream, cfg)
    assert "final-position" in summary["failed"]

"""
Configuration loader -- reads vehicle.json, flight_plan.json and bench.json from a run folder.

Functions
---------
load_configuration(run_dir) -> Configuration
    Parse the three files. Exits immediately if one is absent or a required field is missing.
"""

import json
import sys
from dataclasses import dataclass
from pathlib import Path


@dataclass
class PidConfig:
    kp:           float
    ki:           float
    kd:           float
    iterm_limit:  float
    output_limit: float


@dataclass
class MotorConfig:
    throttle_min:  float
    throttle_max:  float
    base_throttle: float


@dataclass
class LoopConfig:
    frequency_hz: int
    imu_report:   str
    pid:          PidConfig


@dataclass
class LoopsConfig:
    angle: LoopConfig
    rate:  LoopConfig


@dataclass
class TelemetryConfig:
    sample_every: int


@dataclass
class SignsConfig:
    gyro_sign:  int
    ff_sign:    int
    err_sign:   int
    mixer_sign: int


@dataclass
class Configuration:
    setpoint_roll_deg:           float
    start_angle_deg:             float
    loops:                       LoopsConfig
    motor:                       MotorConfig
    telemetry:                   TelemetryConfig
    feedforward_actuator_lag_ms: float | None
    signs:                       SignsConfig


VEHICLE_FILE = "vehicle.json"
FLIGHT_PLAN_FILE = "flight_plan.json"
BENCH_FILE = "bench.json"


def _req(obj, *path, source):
    """Navigate a nested dict by path; exit with a clear message naming the file if any key is missing."""
    cur = obj
    for key in path:
        try:
            cur = cur[key]
        except (KeyError, TypeError):
            sys.exit(f"{source} missing: {'.'.join(str(k) for k in path)}")
    return cur


def _vehicle_req(obj, *path):
    return _req(obj, *path, source=VEHICLE_FILE)


def _load_json(run_dir, name):
    path = Path(run_dir) / name
    if not path.exists():
        sys.exit(f"{name} not found in {run_dir}")
    with open(path, encoding="utf-8") as f:
        return json.load(f)


def _load_pid(pid_raw) -> PidConfig:
    return PidConfig(
        kp=float(_vehicle_req(pid_raw, "kp")),
        ki=float(_vehicle_req(pid_raw, "ki")),
        kd=float(_vehicle_req(pid_raw, "kd")),
        iterm_limit=float(_vehicle_req(pid_raw, "iterm_limit")),
        output_limit=float(_vehicle_req(pid_raw, "output_limit")),
    )

def _load_loop(loop_raw) -> LoopConfig:
    return LoopConfig(
        frequency_hz=int(_vehicle_req(loop_raw, "frequency_hz")),
        imu_report=str(_vehicle_req(loop_raw, "imu_report")),
        pid=_load_pid(_vehicle_req(loop_raw, "pid")),
    )

def load_configuration(run_dir) -> Configuration:
    """Load vehicle.json, flight_plan.json and bench.json from run_dir. Exits immediately if one is absent or malformed."""
    vehicle     = _load_json(run_dir, VEHICLE_FILE)
    flight_plan = _load_json(run_dir, FLIGHT_PLAN_FILE)
    bench       = _load_json(run_dir, BENCH_FILE)

    loops_raw = _vehicle_req(vehicle, "loops")
    motor     = _vehicle_req(vehicle, "motor")
    ff        = vehicle.get("feedforward", {})
    signs_raw = _vehicle_req(vehicle, "signs")
    telemetry = _vehicle_req(vehicle, "telemetry")

    return Configuration(
        setpoint_roll_deg=float(_req(flight_plan, "setpoint", "roll_deg", source=FLIGHT_PLAN_FILE)),
        start_angle_deg=float(_req(bench, "start_angle_deg", source=BENCH_FILE)),
        loops=LoopsConfig(
            angle=_load_loop(_vehicle_req(loops_raw, "angle")),
            rate=_load_loop(_vehicle_req(loops_raw, "rate")),
        ),
        motor=MotorConfig(
            throttle_min=float(_vehicle_req(motor, "throttle_min")),
            throttle_max=float(_vehicle_req(motor, "throttle_max")),
            base_throttle=float(_vehicle_req(motor, "base_throttle")),
        ),
        telemetry=TelemetryConfig(
            sample_every=int(_vehicle_req(telemetry, "sample_every")),
        ),
        feedforward_actuator_lag_ms=float(ff["actuator_lag_ms"]) if "actuator_lag_ms" in ff else None,
        signs=SignsConfig(
            gyro_sign =int(_vehicle_req(signs_raw, "gyro_sign")),
            ff_sign   =int(_vehicle_req(signs_raw, "ff_sign")),
            err_sign  =int(_vehicle_req(signs_raw, "err_sign")),
            mixer_sign=int(_vehicle_req(signs_raw, "mixer_sign")),
        ),
    )

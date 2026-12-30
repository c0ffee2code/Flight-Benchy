"""
Flight telemetry loader for the analyse-flight pipeline.

Provides:
  load_flight(csv_path)                              -> FlightData
  detect_reach_event(flight, setpoint, tolerance_deg) -> ReachEvent | None
  detect_hold_window(flight, reach_event, setpoint, tolerance_deg) -> HoldWindow | None

FlightData holds all CSV columns converted to numpy arrays; quaternions are
converted to roll angles in degrees inline.  No config or spec fields are mixed
in -- those come from configuration_loader / specification_loader.

ReachEvent is present when the encoder entered the tolerance band at least once
(the T->SP reach event -- first entry into the settling window band).
HoldWindow is present when the encoder remained in the band continuously for
at least HOLD_WINDOW_S seconds through to the end of the run (in-position confirmed).
Absence of either object means the respective event did not occur.
"""

import csv
import sys
from dataclasses import dataclass
from pathlib import Path

import numpy as np


HOLD_WINDOW_S = 5.0


@dataclass
class ReachEvent:
    """
    First entry into the +-tolerance band (T->SP reach event).

    Fields
    ------
    start_idx    : Index into FlightData arrays of the first in-band sample.
    start_time_s : Elapsed time from run start to first in-band sample, seconds.
    """
    start_idx:    int
    start_time_s: float


@dataclass
class HoldWindow:
    """
    Confirmed stable hold: encoder remained in band from start_idx to end of run
    for at least HOLD_WINDOW_S seconds (in-position confirmed).

    Fields
    ------
    start_idx    : Index into FlightData arrays where the confirmed hold begins.
    start_time_s : Elapsed time from run start to hold start, seconds.
    duration_s   : Length of the confirmed hold (hold start to end of run), seconds.
    """
    start_idx:    int
    start_time_s: float
    duration_s:   float


@dataclass
class FlightData:
    """
    All telemetry columns from one log.csv, loaded by load_flight().

    ENC_ROLL is a direct degree value from the CSV. IMU_QR/QI quaternion columns
    are converted to imu_roll in degrees inline; the raw quaternion values are not stored.

    Fields
    ------
    t_ms         : Sample timestamps, milliseconds. Shape (n,).
    enc_roll     : Encoder roll angle, degrees (+ve = M1 end lower). Shape (n,).
    imu_roll     : IMU roll angle, degrees (same sign convention). Shape (n,).
    imu_grv_acc  : GRV accuracy (IMU_GRV_ACC), 0=unreliable..3=high. Shape (n,).
    grv_lag_ms   : GRV sample-to-host lag (GRV_LAG_MS, BNO08x SH-2 report delay field,
                   datasheet S1.3.5.3 "Timestamping"), milliseconds. Shape (n,).
    gyro_x       : Calibrated gyroscope rate, degrees/s. Shape (n,).
    imu_gyro_acc : Gyro accuracy (IMU_GYRO_ACC), 0=unreliable..3=high. Shape (n,).
    gyro_lag_ms  : Gyro sample-to-host lag (GYRO_LAG_MS), same source as grv_lag_ms,
                   milliseconds. Shape (n,).
    ang_err      : Outer PID angle error (ANG_ERR), degrees. Shape (n,).
    ang_p        : Outer PID P-term (ANG_P), degrees/s. Shape (n,).
    ang_i        : Outer PID I-term (ANG_I), degrees/s. Shape (n,).
    ang_d        : Outer PID D-term (ANG_D), degrees/s. Shape (n,).
    rate_sp      : Inner-loop rate setpoint (RATE_SP), degrees/s. Shape (n,).
    rate_err     : Inner PID rate error (RATE_ERR), degrees/s. Shape (n,).
    rate_p       : Inner PID P-term (RATE_P), throttle units. Shape (n,).
    rate_i       : Inner PID I-term (RATE_I), throttle units. Shape (n,).
    rate_d       : Inner PID D-term (RATE_D), throttle units. Shape (n,).
    pid_out      : Combined PID output (PID_OUT), throttle units. Shape (n,).
    m1           : Motor 1 throttle command (M1), throttle units. Shape (n,).
    m2           : Motor 2 throttle command (M2), throttle units. Shape (n,).
    m3           : Motor 3 throttle command (M3, co-located with M1), throttle units. Shape (n,).
    m4           : Motor 4 throttle command (M4, co-located with M2), throttle units. Shape (n,).
    dt_ms        : Inner cycle period of the logged row (DT_MS), milliseconds. Shape (n,).
    max_dt_ms    : Worst cycle period across sample_every window (MAX_DT_MS), ms. Shape (n,).
    erpm         : Per-motor eRPM from the bidirectional DShot replies (ERPM_M1..ERPM_M4), as a
                   (4, n) array: NaN where no valid reply was decoded, 0 for AM32's "not running".
                   None for runs logged before bidirectional DShot.
    """
    t_ms:         np.ndarray
    enc_roll:     np.ndarray
    imu_roll:     np.ndarray
    imu_grv_acc:  np.ndarray
    grv_lag_ms:   np.ndarray
    gyro_x:       np.ndarray
    imu_gyro_acc: np.ndarray
    gyro_lag_ms:  np.ndarray
    ang_err:      np.ndarray
    ang_p:     np.ndarray
    ang_i:     np.ndarray
    ang_d:     np.ndarray
    rate_sp:   np.ndarray
    rate_err:  np.ndarray
    rate_p:    np.ndarray
    rate_i:    np.ndarray
    rate_d:    np.ndarray
    pid_out:   np.ndarray
    m1:        np.ndarray
    m2:        np.ndarray
    m3:        np.ndarray
    m4:        np.ndarray
    dt_ms:     np.ndarray
    max_dt_ms: np.ndarray
    erpm:      np.ndarray | None = None


def load_raw_rows(csv_path: Path) -> list:
    """Load log.csv as a list of raw string dicts."""
    with open(csv_path, encoding="utf-8", newline="") as f:
        return list(csv.DictReader(f))


def _quat_to_roll(qr: np.ndarray, qi: np.ndarray) -> np.ndarray:
    return np.degrees(2.0 * np.arctan2(qi, qr))


def load_flight(csv_path: Path) -> FlightData:
    """
    Load log.csv and return a FlightData with all columns as numpy arrays.
    Quaternion columns are converted to roll degrees inline.
    Exits immediately if the file is missing or empty.
    """
    if not csv_path.exists():
        sys.exit(f"log.csv not found: {csv_path}")

    rows = load_raw_rows(csv_path)

    if not rows:
        sys.exit(f"Empty CSV: {csv_path}")

    def col(name: str) -> np.ndarray:
        return np.array([float(r[name]) for r in rows])

    def optional_col(name: str) -> np.ndarray:
        return np.array([float(r[name]) if r[name] != "" else np.nan for r in rows])

    erpm_names = [f"ERPM_M{i}" for i in range(1, 5)]
    erpm = (np.vstack([optional_col(n) for n in erpm_names])
            if all(n in rows[0] for n in erpm_names) else None)

    return FlightData(
        t_ms=col("T_MS"),
        enc_roll=col("ENC_ROLL"),
        imu_roll=_quat_to_roll(col("IMU_QR"), col("IMU_QI")),
        imu_grv_acc=col("IMU_GRV_ACC"),
        grv_lag_ms=col("GRV_LAG_MS"),
        gyro_x=col("GYRO_X"),
        imu_gyro_acc=col("IMU_GYRO_ACC"),
        gyro_lag_ms=col("GYRO_LAG_MS"),
        ang_err=col("ANG_ERR"),
        ang_p=col("ANG_P"),
        ang_i=col("ANG_I"),
        ang_d=col("ANG_D"),
        rate_sp=col("RATE_SP"),
        rate_err=col("RATE_ERR"),
        rate_p=col("RATE_P"),
        rate_i=col("RATE_I"),
        rate_d=col("RATE_D"),
        pid_out=col("PID_OUT"),
        m1=col("M1"),
        m2=col("M2"),
        m3=col("M3"),
        m4=col("M4"),
        dt_ms=col("DT_MS"),
        max_dt_ms=col("MAX_DT_MS"),
        erpm=erpm,
    )


def detect_reach_event(
    flight: FlightData,
    setpoint: float,
    tolerance_deg: float,
) -> ReachEvent | None:
    """
    Return the first entry into the +-tolerance_deg band, or None if never reached.
    """
    enc  = flight.enc_roll
    t_ms = flight.t_ms
    t0   = float(t_ms[0])

    for i in range(len(enc)):
        if abs(float(enc[i]) - setpoint) <= tolerance_deg:
            return ReachEvent(
                start_idx=i,
                start_time_s=float((t_ms[i] - t0) / 1000.0),
            )
    return None


def detect_hold_window(
    flight: FlightData,
    reach_event: ReachEvent | None,
    setpoint: float,
    tolerance_deg: float,
) -> HoldWindow | None:
    """
    Return the confirmed stable hold, or None if not settled.

    Searches for the last sample that exits the band after first reach; the hold
    starts at the sample immediately after it.  Requires the hold to extend
    continuously to the end of the run for at least HOLD_WINDOW_S seconds.

    Returns None immediately if reach_event is None (never reached the band).
    """
    if reach_event is None:
        return None

    enc  = flight.enc_roll
    t_ms = flight.t_ms
    t0   = float(t_ms[0])
    n    = len(enc)

    last_out = None
    for i in range(n - 1, reach_event.start_idx - 1, -1):
        if abs(float(enc[i]) - setpoint) > tolerance_deg:
            last_out = i
            break

    if last_out is None:
        hold_idx = reach_event.start_idx
    elif last_out + 1 < n:
        hold_idx = last_out + 1
    else:
        return None

    hold_dur = float((t_ms[-1] - t_ms[hold_idx]) / 1000.0)
    if hold_dur < HOLD_WINDOW_S:
        return None

    return HoldWindow(
        start_idx=hold_idx,
        start_time_s=float((t_ms[hold_idx] - t0) / 1000.0),
        duration_s=hold_dur,
    )

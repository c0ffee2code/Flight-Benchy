"""
Bench contracts shared by the flight analysis and the preflight sweep check.

The IMU on the vehicle and the encoder on the bench measure the same lever angle. These functions state how they must
agree, so that the preflight sweep (pipelines/flight-runner/scripts/preflight_check.py), which runs before every
flight, and the invariants stage, which runs after it, judge with the same numbers.

All inputs are numpy arrays in encoder convention (positive = M1 end lower): imu_roll and enc_roll in degrees, gyro_x
in deg/s as the controller sees it, t_s in seconds. Each check returns its correlation (NaN when it cannot be computed).
"""
import numpy as np

# The lever starts every run within this many degrees of bench.start_angle_deg
START_TOLERANCE_DEG = 10.0

POSITION_AGREEMENT_MIN = 0.95   # Pearson(imu_roll, enc_roll) must exceed this
GYRO_RATE_SIGN_MAX = -0.4       # Pearson(gyro_x, d enc_roll / dt) must stay below this: contract gyro_x = -phi_dot
RATE_AGREEMENT_MIN = 0.5        # Pearson(d imu_roll / dt, d enc_roll / dt) must exceed this


def pearson(a, b):
    if len(a) < 2:
        return float("nan")
    with np.errstate(invalid="ignore", divide="ignore"):
        v = float(np.corrcoef(a, b)[0, 1])
    return v if np.isfinite(v) else float("nan")


def smooth(x, window=3):
    k = np.ones(window) / window
    return np.convolve(x, k, mode="same")


def central_diff(values, times):
    d = np.empty_like(values)
    d[1:-1] = (values[2:] - values[:-2]) / (times[2:] - times[:-2])
    d[0] = (values[1] - values[0]) / (times[1] - times[0])
    d[-1] = (values[-1] - values[-2]) / (times[-1] - times[-2])
    return d


def position_agreement(imu_roll, enc_roll):
    """IMU and encoder angle move together."""
    return pearson(imu_roll, enc_roll)


def gyro_rate_sign(gyro_x, enc_roll, t_s):
    """The gyro rate has the opposite sign of the encoder's rate (gyro_x = -phi_dot).

    No smoothing before differentiating: np.convolve zero-pads the boundaries, which puts spurious rate spikes at the
    run's edges and corrupts the correlation.
    """
    return pearson(gyro_x, central_diff(enc_roll, t_s))


def rate_agreement(imu_roll, enc_roll, t_s):
    """The IMU angle's rate follows the encoder's rate."""
    return pearson(central_diff(smooth(imu_roll), t_s), central_diff(smooth(enc_roll), t_s))

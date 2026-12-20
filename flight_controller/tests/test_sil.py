"""Software-in-the-loop simulation of the control core against a three-axis plant derived from the frame.

Plant, small angles, body axes (x forward, y right, z down); thrust up, proportional to throttle:
    roll_ddot  = -C * sum(T_i * y_i)     thrust on the right lifts the right side: negative roll
    pitch_ddot = +C * sum(T_i * x_i)     thrust at the front lifts the nose: positive pitch
    yaw_ddot   = +K * sum(T_i * s_i)     a propeller spinning counter-clockwise seen from above (s = +1) turns the
                                         frame clockwise, nose right: positive yaw
The motor positions and spin directions are written here from the frame, not read from the mix table, so a mix
factor of the wrong sign is not cancelled by the plant.

Sensors: the body's attitude and rates are turned into the IMU's axes with the inverse of the mounting the
configuration declares (IMU x right, y forward, z up).
"""
import math

import pytest

from core.control import ControlCore

C = 0.125          # deg/s^2 per throttle unit of torque; sign-correctness only, not fidelity
K = 0.125
DT_S = 1 / 300
STEPS = 9000       # 30 s
GRV_LAG_MS = 5.7
LIMIT = 200.0      # keeps a diverging run finite
TAIL = 1000
ANGLE_BAND_DEG = 5.0
YAW_RATE_BAND = 5.0

# (x forward, y right, spin): front right, rear right, rear left, front left, in motor order
FRAME = ((1, 1, 1), (-1, 1, -1), (-1, -1, 1), (1, -1, -1))


def quaternion_from_euler(roll, pitch, yaw):
    """Body quaternion for ZYX roll, pitch, yaw in degrees."""
    cr, sr = math.cos(math.radians(roll) / 2), math.sin(math.radians(roll) / 2)
    cp, sp = math.cos(math.radians(pitch) / 2), math.sin(math.radians(pitch) / 2)
    cy, sy = math.cos(math.radians(yaw) / 2), math.sin(math.radians(yaw) / 2)
    return (cr * cp * cy + sr * sp * sy,
            sr * cp * cy - cr * sp * sy,
            cr * sp * cy + sr * cp * sy,
            cr * cp * sy - sr * sp * cy)


def body_to_imu(x, y, z):
    """Inverse of the mounting the fixture declares: body forward is IMU y, body right is IMU x, body down is -IMU z."""
    return y, x, -z


def simulate(core, roll=30.0, pitch=-20.0, yaw_rate=60.0):
    yaw = 0.0
    roll_rate = pitch_rate = 0.0
    history = []
    for _ in range(STEPS):
        qr, bx, by, bz = quaternion_from_euler(roll, pitch, yaw)
        throttles = core.step(qr, *body_to_imu(bx, by, bz),
                              *body_to_imu(math.radians(roll_rate), math.radians(pitch_rate), math.radians(yaw_rate)),
                              DT_S, GRV_LAG_MS)
        roll_acc = -C * sum(t * y for t, (x, y, s) in zip(throttles, FRAME))
        pitch_acc = C * sum(t * x for t, (x, y, s) in zip(throttles, FRAME))
        yaw_acc = K * sum(t * s for t, (x, y, s) in zip(throttles, FRAME))
        roll_rate += roll_acc * DT_S
        pitch_rate += pitch_acc * DT_S
        yaw_rate = max(-LIMIT, min(LIMIT, yaw_rate + yaw_acc * DT_S))
        roll = max(-LIMIT, min(LIMIT, roll + roll_rate * DT_S))
        pitch = max(-LIMIT, min(LIMIT, pitch + pitch_rate * DT_S))
        yaw += yaw_rate * DT_S
        history.append((roll, pitch, yaw_rate))
    return history


def settled(history, index, band):
    tail = history[-TAIL:]
    return all(abs(sample[index]) < band for sample in tail)


def test_roll_and_pitch_level_and_yaw_rate_stops(cfg):
    history = simulate(ControlCore(cfg["vehicle"], cfg["flight_plan"]))
    assert settled(history, 0, ANGLE_BAND_DEG), history[-1]
    assert settled(history, 1, ANGLE_BAND_DEG), history[-1]
    assert settled(history, 2, YAW_RATE_BAND), history[-1]


def test_roll_and_pitch_track_a_tilted_setpoint(cfg):
    cfg["flight_plan"]["setpoint"].update(roll_deg=10.0, pitch_deg=-5.0)
    history = simulate(ControlCore(cfg["vehicle"], cfg["flight_plan"]), roll=0.0, pitch=0.0)
    tail = history[-TAIL:]
    assert all(abs(r - 10.0) < ANGLE_BAND_DEG and abs(p + 5.0) < ANGLE_BAND_DEG for r, p, _ in tail), history[-1]


@pytest.mark.parametrize("axis, index, band", [
    ("roll", 0, ANGLE_BAND_DEG), ("pitch", 1, ANGLE_BAND_DEG), ("yaw", 2, YAW_RATE_BAND),
])
def test_an_inverted_mix_column_loses_that_axis(cfg, axis, index, band):
    for motor in cfg["vehicle"]["mixer"]["motors"]:
        motor[axis] = -motor[axis]
    history = simulate(ControlCore(cfg["vehicle"], cfg["flight_plan"]))
    assert not settled(history, index, band)


def test_a_mounting_turned_half_way_round_loses_roll_and_pitch(cfg):
    """The frame declared as mounted backwards (roll and pitch axes reversed, still a rotation)."""
    cfg["vehicle"]["sensor_orientation"]["body_from_imu"] = [[0, -1, 0], [-1, 0, 0], [0, 0, -1]]
    history = simulate(ControlCore(cfg["vehicle"], cfg["flight_plan"]))
    assert not settled(history, 0, ANGLE_BAND_DEG)
    assert not settled(history, 1, ANGLE_BAND_DEG)

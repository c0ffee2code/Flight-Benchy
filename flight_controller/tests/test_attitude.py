"""quaternion_to_euler_deg: aerospace ZYX roll, pitch, yaw in degrees."""
import math

import pytest

from core.attitude import quaternion_to_euler_deg

HALF_ROOT_2 = math.sqrt(0.5)


def about_axis(axis, angle_deg):
    half = math.radians(angle_deg) / 2.0
    s = math.sin(half)
    x, y, z = axis
    return math.cos(half), x * s, y * s, z * s


def product(a, b):
    ar, ai, aj, ak = a
    br, bi, bj, bk = b
    return (ar * br - ai * bi - aj * bj - ak * bk,
            ar * bi + ai * br + aj * bk - ak * bj,
            ar * bj - ai * bk + aj * br + ak * bi,
            ar * bk + ai * bj - aj * bi + ak * br)


def test_identity_is_zero():
    assert quaternion_to_euler_deg(1.0, 0.0, 0.0, 0.0) == pytest.approx((0.0, 0.0, 0.0))


def test_ninety_about_x_is_roll():
    assert quaternion_to_euler_deg(HALF_ROOT_2, HALF_ROOT_2, 0.0, 0.0) == pytest.approx((90.0, 0.0, 0.0))


def test_ninety_about_y_is_pitch():
    # Exactly 90 deg is the gimbal lock: only pitch is meaningful there (see the clamp tests)
    assert quaternion_to_euler_deg(HALF_ROOT_2, 0.0, HALF_ROOT_2, 0.0)[1] == pytest.approx(90.0)
    assert quaternion_to_euler_deg(*about_axis((0, 1, 0), 60.0)) == pytest.approx((0.0, 60.0, 0.0))


def test_ninety_about_z_is_yaw():
    assert quaternion_to_euler_deg(HALF_ROOT_2, 0.0, 0.0, HALF_ROOT_2) == pytest.approx((0.0, 0.0, 90.0))


def test_negative_rotation_gives_negative_angle():
    assert quaternion_to_euler_deg(HALF_ROOT_2, -HALF_ROOT_2, 0.0, 0.0) == pytest.approx((-90.0, 0.0, 0.0))


def test_combined_rotation_is_yaw_then_pitch_then_roll():
    yaw, pitch, roll = 30.0, 20.0, 10.0
    q = product(product(about_axis((0, 0, 1), yaw), about_axis((0, 1, 0), pitch)), about_axis((1, 0, 0), roll))
    assert quaternion_to_euler_deg(*q) == pytest.approx((roll, pitch, yaw))


def test_pitch_argument_is_clamped_at_gimbal_lock():
    # A quaternion a rounding error beyond unit norm: 2*(qr*qj - qk*qi) exceeds 1
    roll, pitch, yaw = quaternion_to_euler_deg(0.7072, 0.0, 0.7072, 0.0)
    assert pitch == pytest.approx(90.0)
    assert not math.isnan(roll) and not math.isnan(yaw)


def test_pitch_clamps_at_minus_ninety():
    pitch = quaternion_to_euler_deg(0.7072, 0.0, -0.7072, 0.0)[1]
    assert pitch == pytest.approx(-90.0)

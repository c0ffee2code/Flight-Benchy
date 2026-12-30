"""The control core: IMU mounting, mixer, configuration checks, loop structure."""
import math

import pytest

from core.attitude import read_body_from_imu, to_body
from core.mixer import QuadXMixer, read_quad_mix
from core.control import ControlCore, assert_dshot_range, assert_loop_ratio, read_duration_s

DT_S = 1 / 300
GRV_LAG_MS = 5.7


def about_imu_axis(axis, angle_deg):
    """The game rotation vector for a rotation of the frame about one IMU axis (0 x, 1 y, 2 z)."""
    half = math.radians(angle_deg) / 2.0
    v = [0.0, 0.0, 0.0]
    v[axis] = math.sin(half)
    return (math.cos(half), *v)


# ---------------------------------------------------------------------------
# Mounting: which IMU axis is which body axis
# ---------------------------------------------------------------------------

@pytest.mark.parametrize("imu_axis, body_index, sign", [
    (1, 0, 1),    # IMU y is the roll axis, same sign
    (0, 1, 1),    # IMU x is the pitch axis, same sign
    (2, 2, -1),   # IMU z is the yaw axis, inverted
])
def test_a_tilt_about_one_imu_axis_moves_one_body_angle(cfg, imu_axis, body_index, sign):
    core = ControlCore(cfg["vehicle"], cfg["flight_plan"])
    angles = core.attitude(*about_imu_axis(imu_axis, 20.0))
    expected = [0.0, 0.0, 0.0]
    expected[body_index] = sign * 20.0
    assert angles == pytest.approx(tuple(expected), abs=1e-9)


def test_gyro_axes_follow_the_same_mounting(cfg):
    core = ControlCore(cfg["vehicle"], cfg["flight_plan"])
    one = math.radians(1.0)
    assert core.body_rates(one, 0.0, 0.0) == pytest.approx((0.0, 1.0, 0.0))
    assert core.body_rates(0.0, one, 0.0) == pytest.approx((1.0, 0.0, 0.0))
    assert core.body_rates(0.0, 0.0, one) == pytest.approx((0.0, 0.0, -1.0))


def test_identity_mounting_passes_axes_through():
    mapping = read_body_from_imu({"sensor_orientation": {"body_from_imu": [[1, 0, 0], [0, 1, 0], [0, 0, 1]]}})
    assert to_body(mapping, 1.0, 2.0, 3.0) == (1.0, 2.0, 3.0)


@pytest.mark.parametrize("matrix, message", [
    ([[1, 0, 0], [0, 1, 0], [0, 0, -1]], "reflection"),
    ([[1, 0, 0], [1, 0, 0], [0, 0, 1]], "each IMU axis once"),
    ([[1, 1, 0], [0, 1, 0], [0, 0, 1]], "one"),
    ([[2, 0, 0], [0, 1, 0], [0, 0, 1]], "one"),
    ([[1, 0, 0], [0, 1, 0]], "3x3"),
])
def test_mounting_that_is_not_a_rotation_is_refused(matrix, message):
    with pytest.raises(ValueError, match=message):
        read_body_from_imu({"sensor_orientation": {"body_from_imu": matrix}})


# ---------------------------------------------------------------------------
# Mixer
# ---------------------------------------------------------------------------

BASE, LOW, HIGH = 280, 48, 500


def mixer(cfg):
    return QuadXMixer(read_quad_mix(cfg["vehicle"]), BASE, LOW, HIGH)


def test_no_output_gives_the_base_throttle_on_every_motor(cfg):
    assert mixer(cfg).compute(0.0, 0.0, 0.0) == (BASE,) * 4


@pytest.mark.parametrize("axis", range(3))
def test_each_axis_raises_the_motors_its_mix_factor_names(cfg, axis):
    table = read_quad_mix(cfg["vehicle"])
    outputs = [0.0, 0.0, 0.0]
    outputs[axis] = 50.0
    throttles = mixer(cfg).compute(*outputs)
    assert throttles == tuple(BASE + 50 * factors[axis] for factors in table)


def test_an_axis_command_adds_no_collective_thrust(cfg):
    for outputs in ((40.0, 0.0, 0.0), (0.0, 40.0, 0.0), (0.0, 0.0, 40.0), (20.0, -30.0, 10.0),
                    (12.7, 0.0, 0.0), (0.0, -3.4, 0.0), (0.0, 0.0, 0.6)):
        assert sum(mixer(cfg).compute(*outputs)) == 4 * BASE


def test_clamping_never_reverses_an_axis(cfg):
    """With every motor clamped, the motors the axis raises still sit at or above those it lowers."""
    table = read_quad_mix(cfg["vehicle"])
    for axis in range(3):
        outputs = [0.0, 0.0, 0.0]
        outputs[axis] = 10_000.0
        throttles = mixer(cfg).compute(*outputs)
        assert all(LOW <= t <= HIGH for t in throttles)
        raised = [t for t, factors in zip(throttles, table) if factors[axis] > 0]
        lowered = [t for t, factors in zip(throttles, table) if factors[axis] < 0]
        assert min(raised) >= max(lowered)


def test_mix_that_puts_torque_into_the_collective_is_refused(cfg):
    cfg["vehicle"]["mixer"]["motors"][0]["roll"] = 1
    with pytest.raises(ValueError, match="roll"):
        read_quad_mix(cfg["vehicle"])


@pytest.mark.parametrize("factor", [0, 2, True, 0.5])
def test_mix_factor_other_than_plus_or_minus_one_is_refused(cfg, factor):
    cfg["vehicle"]["mixer"]["motors"][0]["yaw"] = factor
    with pytest.raises(ValueError):
        read_quad_mix(cfg["vehicle"])


def test_mix_with_other_than_four_motors_is_refused(cfg):
    cfg["vehicle"]["mixer"]["motors"].pop()
    with pytest.raises(ValueError, match="4 motors"):
        read_quad_mix(cfg["vehicle"])


# ---------------------------------------------------------------------------
# Configuration
# ---------------------------------------------------------------------------

def test_motor_range_counts_all_three_axes_at_their_limits(cfg):
    """Each motor takes all three outputs at once: base +- their sum must fit the throttle range."""
    cfg["vehicle"]["motor"]["base_throttle"] = 300  # 300 + 80 + 80 + 40 = 500 fits; one more does not
    ControlCore(cfg["vehicle"], cfg["flight_plan"])
    cfg["vehicle"]["motor"]["base_throttle"] = 301
    with pytest.raises(ValueError, match="output_limit"):
        ControlCore(cfg["vehicle"], cfg["flight_plan"])


def test_rate_loop_without_an_output_limit_is_refused(cfg):
    cfg["vehicle"]["loops"]["rate"]["pid"]["yaw"]["output_limit"] = None
    with pytest.raises(ValueError, match="output_limit"):
        ControlCore(cfg["vehicle"], cfg["flight_plan"])


# ---------------------------------------------------------------------------
# Loop structure
# ---------------------------------------------------------------------------

def test_angle_loops_run_every_outer_tick_on_the_measured_time(cfg):
    core = ControlCore(cfg["vehicle"], cfg["flight_plan"])
    dts = []
    compute = core.roll_angle_pid.compute

    def recording(error, dt, measurement=None):
        dts.append(dt)
        return compute(error, dt, measurement)

    core.roll_angle_pid.compute = recording
    cycle_times = [0.004, 0.0045, 0.0039, 0.005, 0.0044, 0.0038]
    for dt in cycle_times:
        core.step(1.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, dt, GRV_LAG_MS)
    assert dts == [pytest.approx(sum(cycle_times[:3])), pytest.approx(sum(cycle_times[3:]))]


def test_rate_setpoints_hold_between_outer_ticks(cfg):
    core = ControlCore(cfg["vehicle"], cfg["flight_plan"])
    q = about_imu_axis(1, 15.0)
    for _ in range(3):
        core.step(*q, 0.0, 0.0, 0.0, DT_S, GRV_LAG_MS)
    held = (core.last_roll_rate_setpoint, core.last_pitch_rate_setpoint)
    core.step(*q, 0.0, 0.0, 0.0, DT_S, GRV_LAG_MS)
    assert not core.last_is_outer
    assert (core.last_roll_rate_setpoint, core.last_pitch_rate_setpoint) == held


def test_right_side_down_asks_for_a_left_turn_and_raises_the_right_motors(cfg):
    """Rolled right (positive roll): the roll loop asks for negative roll, the right-hand motors speed up."""
    core = ControlCore(cfg["vehicle"], cfg["flight_plan"])
    q = about_imu_axis(1, 15.0)  # IMU y is the roll axis
    for _ in range(3):
        throttles = core.step(*q, 0.0, 0.0, 0.0, DT_S, GRV_LAG_MS)
    assert core.last_roll == pytest.approx(15.0)
    assert core.last_roll_rate_setpoint < 0 and core.last_roll_output < 0
    right = [t for t, m in zip(throttles, cfg["vehicle"]["mixer"]["motors"]) if "right" in m["position"]]
    left = [t for t, m in zip(throttles, cfg["vehicle"]["mixer"]["motors"]) if "left" in m["position"]]
    assert min(right) > max(left)


def test_yaw_has_no_angle_loop(cfg):
    """A yawed frame at rest gets no yaw command: yaw is held by rate only."""
    core = ControlCore(cfg["vehicle"], cfg["flight_plan"])
    for _ in range(9):
        core.step(*about_imu_axis(2, 45.0), 0.0, 0.0, 0.0, DT_S, GRV_LAG_MS)
    assert core.last_yaw == pytest.approx(-45.0)
    assert core.last_yaw_output == 0.0


DSHOT_FLOOR = 48
DSHOT_CEILING = 500


def test_dshot_range_accepts_range_inside_driver_limits():
    assert_dshot_range(48, 500, DSHOT_FLOOR, DSHOT_CEILING)
    assert_dshot_range(90, 300, DSHOT_FLOOR, DSHOT_CEILING)


def test_dshot_range_rejects_max_above_ceiling():
    with pytest.raises(ValueError, match="throttle_max"):
        assert_dshot_range(90, 900, DSHOT_FLOOR, DSHOT_CEILING)


def test_dshot_range_rejects_min_below_floor():
    with pytest.raises(ValueError, match="throttle_min"):
        assert_dshot_range(20, 300, DSHOT_FLOOR, DSHOT_CEILING)


def test_dshot_range_rejects_inverted_range():
    with pytest.raises(ValueError, match="throttle_min"):
        assert_dshot_range(300, 200, DSHOT_FLOOR, DSHOT_CEILING)


def test_loop_ratio_accepts_a_whole_multiple():
    assert_loop_ratio(300, 100)
    assert_loop_ratio(300, 300)


def test_loop_ratio_rejects_a_remainder():
    with pytest.raises(ValueError, match="whole multiple"):
        assert_loop_ratio(300, 70)


def test_loop_ratio_rejects_a_non_positive_frequency():
    with pytest.raises(ValueError, match="positive"):
        assert_loop_ratio(300, 0)


def test_control_core_refuses_a_rate_that_is_not_a_multiple_of_the_angle_rate(cfg):
    cfg["vehicle"]["loops"]["angle"]["frequency_hz"] = 70
    with pytest.raises(ValueError, match="whole multiple"):
        ControlCore(cfg["vehicle"], cfg["flight_plan"])


# ---------------------------------------------------------------------------
# Values that would fail only after arming
# ---------------------------------------------------------------------------

@pytest.mark.parametrize("key", ["base_throttle", "throttle_min", "throttle_max"])
@pytest.mark.parametrize("make", [float, str, lambda value: True])
def test_a_throttle_that_is_not_an_integer_is_refused(cfg, key, make):
    cfg["vehicle"]["motor"][key] = make(cfg["vehicle"]["motor"][key])
    with pytest.raises(ValueError, match=key):
        ControlCore(cfg["vehicle"], cfg["flight_plan"])


@pytest.mark.parametrize("duration_s", [120, 0.5, None])
def test_a_valid_duration_is_read(duration_s):
    assert read_duration_s({"duration_s": duration_s}) == duration_s


@pytest.mark.parametrize("duration_s", ["120", 0, -1, True, [120]])
def test_a_bad_duration_is_refused(duration_s):
    with pytest.raises(ValueError, match="duration_s"):
        read_duration_s({"duration_s": duration_s})


def test_a_missing_duration_is_refused():
    with pytest.raises(KeyError, match="duration_s"):
        read_duration_s({})

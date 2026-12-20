"""The motor start-up between arming and the control loop, and the vehicle.json section that sets it."""
import pytest

from core.startup import ramp_throttles, read_startup, startup_duration_ms


def test_read_startup_returns_the_configured_values(cfg):
    assert read_startup(cfg["vehicle"]) == (5000, 10, 100, 1000)


@pytest.mark.parametrize("key", ["ramp_step", "ramp_step_ms"])
def test_read_startup_refuses_a_ramp_that_never_advances(cfg, key):
    cfg["vehicle"]["startup"][key] = 0
    with pytest.raises(ValueError, match=key):
        read_startup(cfg["vehicle"])


@pytest.mark.parametrize("key", ["settle_ms", "dwell_ms"])
def test_read_startup_refuses_a_negative_wait(cfg, key):
    cfg["vehicle"]["startup"][key] = -1
    with pytest.raises(ValueError, match=key):
        read_startup(cfg["vehicle"])


@pytest.mark.parametrize("key", ["settle_ms", "ramp_step", "ramp_step_ms", "dwell_ms"])
def test_read_startup_refuses_a_value_that_is_not_an_integer(cfg, key):
    cfg["vehicle"]["startup"][key] = 1.5
    with pytest.raises(ValueError, match=key):
        read_startup(cfg["vehicle"])


def test_read_startup_allows_no_settle_and_no_dwell(cfg):
    cfg["vehicle"]["startup"]["settle_ms"] = 0
    cfg["vehicle"]["startup"]["dwell_ms"] = 0
    assert read_startup(cfg["vehicle"])[0] == 0


def test_ramp_runs_from_the_minimum_to_exactly_the_base():
    assert ramp_throttles(90, 130, 10) == [90, 100, 110, 120, 130]


def test_ramp_ends_on_the_base_when_the_step_does_not_divide_the_span():
    assert ramp_throttles(90, 125, 10) == [90, 100, 110, 120, 125]


def test_ramp_is_empty_when_the_base_is_not_above_the_minimum():
    assert ramp_throttles(90, 90, 10) == []
    assert ramp_throttles(90, 80, 10) == []


def test_ramp_never_leaves_the_minimum_to_base_range():
    ramp = ramp_throttles(48, 497, 7)
    assert min(ramp) == 48 and max(ramp) == 497 and ramp == sorted(ramp)


def test_startup_duration_adds_settle_every_ramp_step_and_dwell(cfg):
    motor = cfg["vehicle"]["motor"]
    steps = len(ramp_throttles(motor["throttle_min"], motor["base_throttle"], 10))
    assert startup_duration_ms(cfg["vehicle"]) == 5000 + steps * 100 + 1000


def test_startup_duration_has_no_dwell_without_a_ramp(cfg):
    motor = cfg["vehicle"]["motor"]
    motor["base_throttle"] = motor["throttle_min"]
    assert startup_duration_ms(cfg["vehicle"]) == 5000

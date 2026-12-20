"""The flight loop's fuses and the vehicle.json section that sets them."""
import pytest

from core.fuses import FuseControlDirection, FuseReportStaleness, FuseTripped, read_fuses

STALE_MS = 100
OUTPUT_LIMIT = 130
TRIP_TICKS = 5


def test_read_fuses_returns_the_configured_values(cfg):
    assert read_fuses(cfg["vehicle"]) == (100, 100, 50)


@pytest.mark.parametrize("key", ["imu_stale_ms", "grv_stale_ms", "control_direction_trip_ticks"])
@pytest.mark.parametrize("value", [0, -1, 1.5, True, None])
def test_read_fuses_refuses_a_value_that_is_not_a_positive_integer(cfg, key, value):
    cfg["vehicle"]["fuses"][key] = value
    with pytest.raises(ValueError, match=key):
        read_fuses(cfg["vehicle"])


def test_read_fuses_refuses_a_missing_key(cfg):
    del cfg["vehicle"]["fuses"]["grv_stale_ms"]
    with pytest.raises(KeyError):
        read_fuses(cfg["vehicle"])


def test_staleness_holds_while_reports_arrive():
    fuse = FuseReportStaleness("gyro", STALE_MS, now_ms=0)
    for t in range(0, 1000, 10):
        fuse.update(t)
        fuse.check(t + 5)


def test_staleness_holds_at_exactly_the_limit():
    fuse = FuseReportStaleness("gyro", STALE_MS, now_ms=0)
    fuse.check(STALE_MS)


def test_staleness_trips_past_the_limit_and_names_the_report():
    fuse = FuseReportStaleness("game rotation vector", STALE_MS, now_ms=0)
    fuse.update(50)
    with pytest.raises(FuseTripped, match="game rotation vector"):
        fuse.check(50 + STALE_MS + 1)


def test_staleness_counts_from_construction_when_no_report_ever_arrives():
    fuse = FuseReportStaleness("gyro", STALE_MS, now_ms=1000)
    fuse.check(1000 + STALE_MS)
    with pytest.raises(FuseTripped):
        fuse.check(1000 + STALE_MS + 1)


def test_staleness_uses_the_clock_difference_it_is_given():
    """On the Pico the tick counter wraps; the fuse must use the wrap-aware difference it was handed."""
    period = 1 << 30

    def wrapping_diff(later, earlier):
        return ((later - earlier + period // 2) % period) - period // 2

    fuse = FuseReportStaleness("gyro", STALE_MS, now_ms=period - 10, ticks_diff=wrapping_diff)
    fuse.check(20)  # 30 ms after construction, across the wrap
    with pytest.raises(FuseTripped):
        fuse.check(STALE_MS)  # 110 ms after construction


def test_control_direction_trips_after_trip_ticks_of_saturated_non_shrinking_error():
    fuse = FuseControlDirection("roll", OUTPUT_LIMIT, TRIP_TICKS)
    for _ in range(TRIP_TICKS - 1):
        fuse.update(OUTPUT_LIMIT, 10.0)
    with pytest.raises(FuseTripped, match="roll control direction"):
        fuse.update(-OUTPUT_LIMIT, 10.0)


def test_control_direction_resets_when_the_error_shrinks():
    fuse = FuseControlDirection("roll", OUTPUT_LIMIT, TRIP_TICKS)
    err = 10.0
    for _ in range(TRIP_TICKS * 4):
        fuse.update(OUTPUT_LIMIT, err)
        err -= 0.1


def test_control_direction_resets_when_the_output_leaves_saturation():
    fuse = FuseControlDirection("roll", OUTPUT_LIMIT, TRIP_TICKS)
    for _ in range(TRIP_TICKS * 4):
        for _ in range(TRIP_TICKS - 1):
            fuse.update(OUTPUT_LIMIT, 10.0)
        fuse.update(OUTPUT_LIMIT - 1, 10.0)


def test_control_direction_is_off_without_an_output_limit():
    fuse = FuseControlDirection("roll", None, TRIP_TICKS)
    for _ in range(TRIP_TICKS * 4):
        fuse.update(1e6, 10.0)

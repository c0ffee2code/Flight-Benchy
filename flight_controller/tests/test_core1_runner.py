"""The Core 1 command loop and the motor stop built on it, with a simulated clock and no thread."""
import sys
import types
from pathlib import Path

import pytest

SRC = Path(__file__).resolve().parents[1] / "src"
INTERVAL_US = 1000


class Clock:
    def __init__(self):
        self.now = 0

    def sleep_us(self, us):
        self.now += us

    def sleep_ms(self, ms):
        self.now += ms * 1000


@pytest.fixture
def clock(monkeypatch):
    clock = Clock()
    utime = types.ModuleType("utime")
    utime.ticks_us = lambda: clock.now
    utime.ticks_add = lambda a, b: a + b
    utime.ticks_diff = lambda a, b: a - b
    utime.sleep_us = clock.sleep_us
    utime.sleep_ms = clock.sleep_ms
    monkeypatch.setitem(sys.modules, "utime", utime)
    monkeypatch.delitem(sys.modules, "core1_runner", raising=False)
    yield clock
    sys.modules.pop("core1_runner", None)


@pytest.fixture
def motors(clock, monkeypatch):
    stubs = {"micropython": {"const": lambda value: value}, "machine": {"Pin": object},
             "dshot_pio": {"BidirectionalDShot": object, "DSHOT_SPEEDS": types.SimpleNamespace(DSHOT600=600)},
             "motor_group": {"MotorGroup": object}}
    for name, attributes in stubs.items():
        module = types.ModuleType(name)
        module.__dict__.update(attributes)
        monkeypatch.setitem(sys.modules, name, module)
    monkeypatch.delitem(sys.modules, "motors", raising=False)
    import motors
    yield motors
    sys.modules.pop("motors", None)


def run_loop(clock, costs_us):
    """Run the loop for one update per entry of costs_us. Returns (runner, start time of each update)."""
    from core1_runner import Core1Runner
    starts = []

    def update():
        starts.append(clock.now)
        clock.now += costs_us[len(starts) - 1]
        if len(starts) == len(costs_us):
            runner.running = False

    runner = Core1Runner(update, INTERVAL_US)
    runner.running = True
    runner.stopped = False
    runner.loop()
    return runner, starts


def test_the_period_does_not_depend_on_what_an_update_costs(clock):
    runner, starts = run_loop(clock, [100, 900, 10, 500])
    assert starts == [0, 1000, 2000, 3000]
    assert runner.schedule_behind_count == 0


def test_an_overrun_skips_whole_periods_and_is_counted(clock):
    runner, starts = run_loop(clock, [100, 2500, 100, 100])
    assert starts == [0, 1000, 4000, 5000]
    assert runner.schedule_behind_count == 1


def test_an_error_in_the_update_ends_the_loop_and_is_kept(clock):
    from core1_runner import Core1Runner
    failure = OSError("state machine")

    def update():
        raise failure

    runner = Core1Runner(update, INTERVAL_US)
    runner.running = True
    runner.stopped = False
    runner.loop()
    assert runner.error is failure
    assert runner.stopped and not runner.running


def test_an_unpaced_loop_is_refused(clock):
    from core1_runner import Core1Runner
    with pytest.raises(ValueError, match="interval_us"):
        Core1Runner(lambda: None, 0)


def test_stop_reports_a_loop_that_does_not_exit(clock):
    from core1_runner import Core1Runner
    runner = Core1Runner(lambda: None, INTERVAL_US)
    runner.running = True
    runner.stopped = False
    assert runner.stop() is False
    assert "did not exit" in str(runner.error)


class Recorded:
    """A motor group and a runner that write down what is done to them."""

    motor_count = 4

    def __init__(self, clock, running=True, error=None, exits=True):
        self.clock, self.running, self.error, self.exits = clock, running, error, exits
        self.calls = []

    def set_all_throttles(self, throttles):
        self.calls.append(("throttles", throttles, self.clock.now))

    def stop(self):
        self.calls.append(("stop loop", self.clock.now))
        return self.exits

    def deactivate(self):
        self.calls.append(("end signal",))


def test_stopping_sends_throttle_zero_before_the_loop_stops_and_the_signal_ends(clock, motors):
    both = Recorded(clock)
    assert motors.stop_motors(both, both) is True
    assert both.calls == [("throttles", [0, 0, 0, 0], 0), ("stop loop", motors.STOP_SETTLE_MS * 1000), ("end signal",)]


def test_the_signal_ends_even_when_the_loop_does_not_exit(clock, motors):
    both = Recorded(clock, exits=False)
    assert motors.stop_motors(both, both) is False
    assert both.calls[-1] == ("end signal",)


def test_a_loop_that_already_died_is_sent_no_throttle(clock, motors):
    both = Recorded(clock, running=False, error=OSError("died"))
    assert motors.stop_motors(both, both) is True
    assert both.calls == [("stop loop", 0), ("end signal",)]

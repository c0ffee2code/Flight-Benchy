"""flight.run() with the hardware stubbed out: what is refused before arming, and how a run's outcome is reported."""
import importlib
import json
import sys
import types
from pathlib import Path

import pytest


class Runner:
    def __init__(self):
        self.error = None
        self.schedule_behind_count = 0


@pytest.fixture
def flight(monkeypatch, cfg, tmp_path):
    """The flight module with stub hardware."""
    def stub(name, **members):
        module = types.ModuleType(name)
        module.__dict__.update(members)
        monkeypatch.setitem(sys.modules, name, module)
        return module

    stub("micropython", const=lambda value: value)
    stub("utime", ticks_ms=lambda: 0)
    stub("ujson", load=json.load)
    stub("bno08x", BNO08X=object, SensorResetError=type("SensorResetError", (Exception,), {}))
    stub("motor_group", MotorGroup=type("MotorGroup", (), {"MIN_THROTTLE": 48, "THROTTLE_CEILING": 1000}))
    sink = types.SimpleNamespace(path=None, init_session=lambda name: None)
    recorder = types.SimpleNamespace(begin_session=lambda: None, end_session=lambda: None,
                                     write_crash_log=lambda exc: None)
    stub("recorder", TelemetryRecorder=lambda every, sink: recorder, SdSink=None, BlackholeSink=lambda: sink)
    stub("imu", bring_up_imu=lambda grv_hz, gyro_hz: object())
    stub("start_line", make=lambda: types.SimpleNamespace(value=lambda level: None))
    runner = Runner()
    calls = []
    motors = stub("motors",
                  start_motors=lambda: calls.append("start") or (object(), runner),
                  arm_group=lambda group, runner: 2000,
                  stop_motors=lambda group, runner: calls.append("stop") or True)

    cfg["vehicle"]["telemetry"]["sink"] = "none"
    monkeypatch.chdir(tmp_path)
    monkeypatch.setattr(sys, "print_exception", lambda exc: None, raising=False)  # MicroPython only
    for name in ("board", "flight"):  # imported fresh against the stubs, and forgotten afterwards
        monkeypatch.setitem(sys.modules, name, None)
        del sys.modules[name]
    module = importlib.import_module("flight")
    module.start_up_motors = lambda group, runner, vehicle: None
    module.stabilize = lambda *args, **kwargs: None

    def fly():
        for name in ("vehicle", "flight_plan"):
            Path(name + ".json").write_text(json.dumps(cfg[name]), encoding="utf-8")
        module.run()

    return types.SimpleNamespace(module=module, fly=fly, runner=runner, calls=calls, motors=motors)


def test_a_run_that_goes_well_is_completed(flight, capsys):
    flight.fly()
    assert "Outcome: completed" in capsys.readouterr().out
    assert flight.calls == ["start", "stop"]


@pytest.mark.parametrize("duration_s", ["120", 0])
def test_a_bad_duration_is_refused_before_the_motors_start(flight, cfg, capsys, duration_s):
    cfg["flight_plan"]["duration_s"] = duration_s
    with pytest.raises(flight.module.FlightAborted):
        flight.fly()
    assert "duration_s" in capsys.readouterr().out
    assert flight.calls == []


def test_a_fractional_throttle_is_refused_before_the_motors_start(flight, cfg):
    cfg["vehicle"]["motor"]["base_throttle"] = float(cfg["vehicle"]["motor"]["base_throttle"])
    with pytest.raises(flight.module.FlightAborted):
        flight.fly()
    assert flight.calls == []


def test_a_command_loop_that_dies_after_the_last_check_aborts_the_run(flight, capsys):
    flight.module.stabilize = lambda *args, **kwargs: setattr(flight.runner, "error", OSError("pio"))
    with pytest.raises(flight.module.FlightAborted):
        flight.fly()
    assert "Outcome: aborted: Core 1 loop died: OSError: pio" in capsys.readouterr().out


def test_a_command_loop_death_that_ended_the_run_is_reported_once(flight, capsys):
    def die(*args, **kwargs):
        flight.runner.error = OSError("pio")
        raise flight.runner.error

    flight.module.stabilize = die
    with pytest.raises(flight.module.FlightAborted):
        flight.fly()
    assert "Outcome: aborted: OSError: pio\n" in capsys.readouterr().out

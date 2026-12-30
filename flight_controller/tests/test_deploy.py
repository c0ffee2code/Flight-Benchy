"""The deploy tool: the vehicle's own files are all on the list, and a bad configuration never reaches the Pico."""
import ast
import json
import sys
from pathlib import Path

import pytest

VEHICLE = Path(__file__).resolve().parents[1]
SRC = VEHICLE / "src"
sys.path.insert(0, str(VEHICLE / "tools"))

import deploy  # noqa: E402

BUILT_INTO_MICROPYTHON = {"_thread", "array", "gc", "machine", "math", "micropython", "os", "select", "struct", "sys", "time",
                          "ujson", "utime"}
RUN_ON_THE_PICO = ("motor_check.py", "tare.py", "clear_sd.py")
FLOOR, CEILING = 48, 1000
DSHOT_LOWEST, DSHOT_HIGHEST = 48, 2047   # the protocol's own throttle range


def sources(folder):
    return [path for path in folder.rglob("*.py") if "__pycache__" not in path.parts]


def test_every_source_file_is_deployed_and_exists():
    """A module missing from the list fails on the Pico with an ImportError no PC test sees."""
    assert sorted(local for local, _ in deploy.VEHICLE_FILES) == sorted(p.relative_to(SRC).as_posix() for p in sources(SRC))


def test_no_two_files_share_a_name_on_the_pico():
    names = [remote for _, remote in deploy.VEHICLE_FILES + deploy.DRIVER_FILES] + deploy.CONFIG_FILES
    assert len(names) == len(set(names))


def test_everything_the_flight_code_imports_is_deployed():
    deployed = {remote[:-len(".py")].replace("/", ".") for _, remote in deploy.VEHICLE_FILES + deploy.DRIVER_FILES}
    for path in sources(SRC) + [VEHICLE / "tools" / name for name in RUN_ON_THE_PICO]:
        for node in ast.walk(ast.parse(path.read_text(encoding="utf-8"))):
            names = []
            if isinstance(node, ast.Import):
                names = [alias.name for alias in node.names]
            elif isinstance(node, ast.ImportFrom):
                names = [node.module]
            for name in names:
                assert name in deployed | BUILT_INTO_MICROPYTHON, (path.name, name)


def test_the_flight_program_accepts_the_vehicles_configuration():
    vehicle, flight_plan = [json.loads(path.read_text(encoding="utf-8")) for path, _ in deploy.config_uploads()]
    deploy.check_configuration(vehicle, flight_plan, DSHOT_LOWEST, DSHOT_HIGHEST)


def test_the_drivers_are_drivers_not_test_bench_code():
    assert not [local for local, _ in deploy.DRIVER_FILES if "tests/" in local]


@pytest.fixture
def config_folder(tmp_path, monkeypatch, cfg):
    """A folder with the tests' configuration; no Pico: every mpremote call is written down."""
    calls = []
    monkeypatch.setattr(deploy, "CONFIG", tmp_path)
    monkeypatch.setattr(deploy, "driver_throttle_limits", lambda: (FLOOR, CEILING))
    monkeypatch.setattr(deploy, "mpremote", lambda *args, **kwargs: calls.append(args) or type("R", (), {"returncode": 0}))
    monkeypatch.setattr(deploy, "RESET_SETTLE_S", 0)

    def write():
        for name in ("vehicle", "flight_plan"):
            (tmp_path / (name + ".json")).write_text(json.dumps(cfg[name]), encoding="utf-8")
    write()
    return cfg, write, calls


def test_a_valid_configuration_is_uploaded_then_the_pico_is_reset(config_folder):
    _, _, calls = config_folder
    assert deploy.deploy() is True
    assert [args[-1] for args in calls if args[0] == "cp"] == [":vehicle.json", ":flight_plan.json"]
    assert calls[-1] == ("reset",)


def test_a_refused_configuration_uploads_nothing(config_folder, capsys):
    cfg, write, calls = config_folder
    cfg["vehicle"]["motor"]["throttle_max"] = CEILING + 1
    write()
    assert deploy.deploy(full=True) is False
    assert calls == []
    assert "throttle_max" in capsys.readouterr().out


def test_a_missing_key_uploads_nothing(config_folder, capsys):
    cfg, write, calls = config_folder
    del cfg["vehicle"]["fuses"]["grv_stale_ms"]
    write()
    assert deploy.deploy() is False
    assert calls == []
    assert "grv_stale_ms" in capsys.readouterr().out


def test_a_file_that_is_not_json_uploads_nothing(config_folder):
    _, _, calls = config_folder
    (deploy.CONFIG / "vehicle.json").write_text("{", encoding="utf-8")
    assert deploy.deploy() is False
    assert calls == []


def test_source_constant_reads_plain_and_const_values():
    source = "class A:\n    LOW = 48  # note\nHIGH = const(1000)\n"
    assert deploy.source_constant("LOW", source) == 48
    assert deploy.source_constant("HIGH", source) == 1000
    with pytest.raises(ValueError, match="MISSING"):
        deploy.source_constant("MISSING", source)

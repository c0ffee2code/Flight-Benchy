"""The preflight stage of the runner, with the two Picos and the PC check replaced by stand-ins."""
import subprocess
import sys
from pathlib import Path

import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / "bench" / "flight-runner"))

import run  # noqa: E402


@pytest.fixture
def stage(monkeypatch):
    """Stand-ins that record the order of the steps; a test changes `outcome` to make a step fail."""
    outcome = {"recorder": None, "sweep": (0, "Done", False), "check": 0}
    steps = []

    def start_recorder(out_path, max_record_s, upload):
        steps.append("record")
        if outcome["recorder"]:
            raise run.RecorderError(outcome["recorder"])
        return "recorder-process"

    def run_on_pico(script, log_path, timeout_s):
        steps.append(Path(script).name)
        return outcome["sweep"]

    def check(args, **kwargs):
        steps.append(Path(args[1]).name)
        return subprocess.CompletedProcess(args, outcome["check"], stdout="check output", stderr="")

    monkeypatch.setattr(run, "start_recorder", start_recorder)
    monkeypatch.setattr(run, "run_on_pico", run_on_pico)
    monkeypatch.setattr(run, "finish_recorder", lambda proc: steps.append("finish"))
    monkeypatch.setattr(run, "quiet_hard_reset", lambda: steps.append("reset") or True)
    monkeypatch.setattr(run.subprocess, "run", check)
    return outcome, steps


def test_passing_preflight_records_sweeps_then_checks(stage, tmp_path):
    _, steps = stage
    assert run.run_preflight(tmp_path) is None
    assert steps == ["record", "preflight_sweep.py", "finish", "preflight_check.py"]


def test_no_sweep_without_the_recorder(stage, tmp_path):
    outcome, steps = stage
    outcome["recorder"] = "no wingman"
    message, rig_state = run.run_preflight(tmp_path)
    assert "no wingman" in message and rig_state == "ok"
    assert steps == ["record"]


@pytest.mark.parametrize("sweep", [(1, "Traceback", False), (-9, "", True)])
def test_failed_sweep_is_not_checked(stage, tmp_path, sweep):
    outcome, steps = stage
    outcome["sweep"] = sweep
    _, rig_state = run.run_preflight(tmp_path)
    assert rig_state == "needs_human"
    assert "preflight_check.py" not in steps
    assert ("reset" in steps) == sweep[2]


def test_failed_check_fails_the_stage(stage, tmp_path):
    outcome, _ = stage
    outcome["check"] = 1
    _, rig_state = run.run_preflight(tmp_path)
    assert rig_state == "needs_human"

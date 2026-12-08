"""The telemetry sink: how vehicle.json selects it, and that both sinks offer the same methods."""
import ast
from pathlib import Path

import pytest

from core.control import check_telemetry_sink

RECORDER = Path(__file__).resolve().parents[1] / "src" / "telemetry" / "recorder.py"


def public_methods(class_name):
    """Public method names of a class in recorder.py (which imports machine, so it is parsed, not imported)."""
    tree = ast.parse(RECORDER.read_text(encoding="utf-8"))
    node = next(n for n in tree.body if isinstance(n, ast.ClassDef) and n.name == class_name)
    return {f.name for f in node.body if isinstance(f, ast.FunctionDef) and not f.name.startswith("_")}


@pytest.mark.parametrize("sink", ["sd", "none"])
def test_known_sink_is_accepted(cfg, sink):
    cfg["vehicle"]["telemetry"]["sink"] = sink
    assert check_telemetry_sink(cfg["vehicle"]) == sink


@pytest.mark.parametrize("sink", ["SD", "None", "", "flash", None, False])
def test_unknown_sink_is_refused(cfg, sink):
    cfg["vehicle"]["telemetry"]["sink"] = sink
    with pytest.raises(ValueError, match="telemetry.sink"):
        check_telemetry_sink(cfg["vehicle"])


def test_missing_sink_is_refused(cfg):
    del cfg["vehicle"]["telemetry"]["sink"]
    with pytest.raises(KeyError, match="sink"):
        check_telemetry_sink(cfg["vehicle"])


def test_null_sink_offers_the_methods_of_the_sd_sink():
    assert public_methods("BlackholeSink") == public_methods("SdSink")

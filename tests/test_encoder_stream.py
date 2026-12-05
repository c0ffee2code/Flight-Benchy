"""The wingman's encoder recording on the PC: parsing, degrees, time alignment, the merge into log.csv."""
import ast
import sys
from pathlib import Path

import numpy as np
import pytest

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "pipelines" / "flight-runner" / "scripts"))

import encoder_stream  # noqa: E402

AS5600_DRIVER = ROOT / "dependencies" / "AS5600" / "driver" / "as5600.py"


def driver_functions():
    """The AS5600 driver's own wrap_error/to_degrees and constants, without importing machine."""
    tree = ast.parse(AS5600_DRIVER.read_text(encoding="utf-8"))
    wanted = {"STEPS", "DEG_PER_STEP", "wrap_error", "to_degrees"}
    nodes = []
    for node in tree.body:
        if isinstance(node, ast.FunctionDef) and node.name in wanted:
            nodes.append(node)
        elif isinstance(node, ast.Assign) and any(getattr(t, "id", None) in wanted for t in node.targets):
            nodes.append(node)
    namespace = {"const": lambda value: value}
    exec(compile(ast.Module(body=nodes, type_ignores=[]), str(AS5600_DRIVER), "exec"), namespace)
    return namespace


def stream_text(samples, end=None, prefix="OK"):
    lines = [prefix + "START sda=0 scl=1 sync_pin=15 period_us=5000"]
    lines += ["E %d %d %d" % s for s in samples]
    if end is not False:
        lines.append(end or "END samples=%d missed=0 reason=ended" % len(samples))
    return "\n".join(lines) + "\n"


def test_degrees_mirror_matches_the_driver_for_every_raw_value():
    driver = driver_functions()
    for axis_center in (0, 2374, 4095):
        for raw in range(encoder_stream.ENCODER_STEPS):
            assert encoder_stream.to_degrees(raw, axis_center, False) == driver["to_degrees"](raw, axis_center)


def test_invert_flips_the_sign():
    assert encoder_stream.to_degrees(2474, 2374, True) == -encoder_stream.to_degrees(2474, 2374, False)


def test_complete_stream_is_valid():
    stream = encoder_stream.parse_stream(stream_text([(0, 0, 2000), (1, 5000, 2001), (2, 10000, 2002)]))
    assert stream.valid, stream.problems
    assert stream.start["period_us"] == 5000
    assert stream.raw == [2000, 2001, 2002]


def test_index_gap_is_invalid():
    stream = encoder_stream.parse_stream(stream_text([(0, 0, 1), (2, 10000, 1)], end="END samples=3 missed=0 reason=ended"))
    assert any("gap" in p for p in stream.problems)


def test_missing_end_is_invalid():
    stream = encoder_stream.parse_stream(stream_text([(0, 0, 1), (1, 5000, 1)], end=False))
    assert any("END" in p for p in stream.problems)


def test_timeout_reason_is_invalid():
    text = stream_text([], end="END samples=0 missed=0 reason=timeout: the start line never went high")
    stream = encoder_stream.parse_stream(text)
    assert any("timeout: the start line never went high" in p for p in stream.problems)


def test_sample_count_mismatch_is_invalid():
    stream = encoder_stream.parse_stream(stream_text([(0, 0, 1), (1, 5000, 1)], end="END samples=5 missed=0 reason=ended"))
    assert any("5 samples" in p for p in stream.problems)


def test_missed_deadlines_are_a_fact_not_a_failure():
    stream = encoder_stream.parse_stream(stream_text([(0, 0, 1), (1, 15000, 1)], end="END samples=2 missed=2 reason=ended"))
    assert stream.valid
    assert stream.missed == 2


def test_wrapped_sample_times_are_invalid():
    stream = encoder_stream.parse_stream(stream_text([(0, 1_073_740_000, 1), (1, 5000, 1)]))
    assert any("not increasing" in p for p in stream.problems)


def test_samples_land_on_the_flight_time_axis():
    stream = encoder_stream.parse_stream(stream_text([(0, 0, 1), (1, 5000, 1), (2, 10000, 1)]))
    assert list(encoder_stream.flight_times_ms(stream, 120_000)) == [120_000.0, 120_005.0, 120_010.0]


def test_interpolation_outside_the_recording_is_refused():
    with pytest.raises(ValueError, match="outside"):
        encoder_stream.interpolate_at(np.array([0.0, 10.0]), np.array([0.0, 1.0]), [11.0])


def test_merge_puts_enc_roll_after_t_ms():
    log = "T_MS,IMU_QR,M1\n100,0.5,200\n105,0.6,210\n"
    merged = encoder_stream.merge_into_log_csv(log, np.array([100.0, 110.0]), np.array([10.0, 20.0]))
    assert merged == "T_MS,ENC_ROLL,IMU_QR,M1\n100,10.000,0.5,200\n105,15.000,0.6,210\n"


def test_merge_refuses_a_log_that_already_has_the_encoder():
    with pytest.raises(ValueError, match="already"):
        encoder_stream.merge_into_log_csv("T_MS,ENC_ROLL\n1,2\n", np.array([0.0, 2.0]), np.array([0.0, 0.0]))


def test_merged_log_matches_the_analyser_column_layout():
    """pull_flights writes log.csv without ENC_ROLL; after the merge the header is the one the analyser has always read."""
    import pull_flights
    header = pull_flights._LOG_CSV_HEADER.split(",")
    assert encoder_stream.ENC_COLUMN not in header
    merged = encoder_stream.merge_into_log_csv(",".join(header) + "\n", np.array([0.0, 1.0]), np.array([0.0, 0.0]))
    assert merged.splitlines()[0].split(",")[:2] == ["T_MS", "ENC_ROLL"]

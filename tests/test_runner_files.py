"""PC-side pieces of a run: the deploy list, the encoder merge into a pulled session, loading the configuration."""
import json
import struct
import sys
from pathlib import Path

import pytest

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "pipelines" / "flight-runner"))
sys.path.insert(0, str(ROOT / "pipelines" / "flight-runner" / "scripts"))
sys.path.insert(0, str(ROOT / "pipelines" / "flight-analyser" / "scripts"))

import deploy  # noqa: E402
import encoder_stream  # noqa: E402
import pull_flights  # noqa: E402
from pc import RECORD_FMT  # noqa: E402  (put on sys.path by pull_flights)
import run  # noqa: E402  (imported for the check that the runner loads on the PC)
from configuration_loader import load_configuration  # noqa: E402


def test_every_deployed_file_exists():
    for local, _ in deploy.SOURCE_FILES + deploy.CONFIG_FILES:
        assert (ROOT / local).is_file(), local


def test_every_flight_source_file_is_deployed():
    """A module of the vehicle missing from the deploy list fails on the Pico with an ImportError no PC test sees."""
    src = ROOT / "flight_controller" / "src"
    deployed = {local for local, _ in deploy.SOURCE_FILES}
    missing = [str(path.relative_to(ROOT).as_posix()) for path in src.rglob("*.py")
               if "__pycache__" not in path.parts and path.relative_to(ROOT).as_posix() not in deployed]
    assert missing == []


def test_the_flight_pico_gets_no_encoder_driver():
    assert all(remote != "as5600.py" for _, remote in deploy.SOURCE_FILES)


def write_config_files(folder, cfg):
    for name in ("vehicle", "flight_plan", "bench"):
        (folder / (name + ".json")).write_text(json.dumps(cfg[name]), encoding="utf-8")


def pulled_session(folder, cfg, stream_text=None, device=None):
    """A session folder as pull_flights.py leaves it before the merge: log.csv, vehicle.json, flight_plan.json, session.json.

    The bench's files are written by place_bench_files in a real pull; here the test writes them itself."""
    rows = []
    for t_ms in (100_010, 100_020, 100_030):
        values = [t_ms] + [0.0] * 19 + [200, 210, 200, 210, 3, 4, 0, 0, 0, 0]
        rows.append(struct.pack(RECORD_FMT, *values))
    log_csv = pull_flights._decode_log_bin(b"".join(rows))
    (folder / encoder_stream.LOG_CSV_FILE).write_text(log_csv, encoding="utf-8")
    write_config_files(folder, cfg)
    manifest = {"session": folder.name, "device": {"line_high_ticks_ms": 100_000} if device is None else device}
    (folder / pull_flights.MANIFEST_FILE).write_text(json.dumps(manifest), encoding="utf-8")
    if stream_text is not None:
        (folder / encoder_stream.FLIGHT_STREAM_FILE).write_text(stream_text, encoding="utf-8")
    return log_csv


def flat_stream(cfg, n=10):
    center = cfg["bench"]["encoder"]["axis_center"]
    samples = ["E %d %d %d" % (i, i * 5000, center) for i in range(n)]
    return ("OKSTART sda=0 scl=1 sync_pin=15 period_us=5000\n" + "\n".join(samples)
            + "\nEND samples=%d missed=0 reason=ended\n" % n)


def manifest_of(folder):
    return json.loads((folder / pull_flights.MANIFEST_FILE).read_text(encoding="utf-8"))


def test_pull_merges_enc_roll_into_the_log(tmp_path, cfg):
    pulled_session(tmp_path, cfg, flat_stream(cfg))

    pull_flights.merge_encoder(tmp_path)

    header, *body = (tmp_path / encoder_stream.LOG_CSV_FILE).read_text(encoding="utf-8").splitlines()
    assert header.split(",")[:2] == ["T_MS", "ENC_ROLL"]
    assert [row.split(",")[1] for row in body] == ["0.000"] * 3
    assert (tmp_path / encoder_stream.ENCODER_CSV_FILE).exists()
    manifest = manifest_of(tmp_path)
    assert manifest["encoder"]["samples"] == 10
    assert "record_failure" not in manifest
    assert manifest["device"]["line_high_ticks_ms"] == 100_000


def test_merge_reads_the_encoder_settings_from_the_sessions_bench_json(tmp_path, cfg):
    pulled_session(tmp_path, cfg, flat_stream(cfg))
    bench = dict(cfg["bench"], encoder=dict(cfg["bench"]["encoder"], axis_center=cfg["bench"]["encoder"]["axis_center"] + 100))
    (tmp_path / "bench.json").write_text(json.dumps(bench), encoding="utf-8")

    pull_flights.merge_encoder(tmp_path)

    body = (tmp_path / encoder_stream.LOG_CSV_FILE).read_text(encoding="utf-8").splitlines()[1:]
    assert all(row.split(",")[1] != "0.000" for row in body)


def test_invalid_recording_leaves_the_log_alone_and_says_why(tmp_path, cfg):
    log_csv = pulled_session(tmp_path, cfg, "OKSTART sda=0\nE 0 0 1\n")
    pull_flights.merge_encoder(tmp_path)
    assert (tmp_path / encoder_stream.LOG_CSV_FILE).read_text(encoding="utf-8") == log_csv
    assert "END" in manifest_of(tmp_path)["record_failure"]


def test_session_without_recording_is_marked(tmp_path, cfg):
    pulled_session(tmp_path, cfg)
    pull_flights.merge_encoder(tmp_path)
    assert "not recorded by the wingman" in manifest_of(tmp_path)["record_failure"]


def test_flight_that_never_raised_the_line_is_marked(tmp_path, cfg):
    pulled_session(tmp_path, cfg, flat_stream(cfg), device={})
    pull_flights.merge_encoder(tmp_path)
    assert "line_high_ticks_ms" in manifest_of(tmp_path)["record_failure"]


def test_recording_shorter_than_the_log_is_refused(tmp_path, cfg):
    pulled_session(tmp_path, cfg, flat_stream(cfg, n=3))   # covers 100_000..100_010 ms, the log runs to 100_030
    pull_flights.merge_encoder(tmp_path)
    assert "outside the encoder recording" in manifest_of(tmp_path)["record_failure"]


def test_analyser_loads_the_current_config(tmp_path, cfg):
    write_config_files(tmp_path, cfg)
    loaded = load_configuration(tmp_path)
    assert loaded.start_angle_deg == cfg["bench"]["start_angle_deg"]
    assert loaded.setpoint_roll_deg == cfg["flight_plan"]["setpoint"]["roll_deg"]
    assert loaded.telemetry.sample_every == cfg["vehicle"]["telemetry"]["sample_every"]


def test_analyser_refuses_a_run_folder_without_bench_json(tmp_path, cfg):
    write_config_files(tmp_path, cfg)
    (tmp_path / "bench.json").unlink()
    with pytest.raises(SystemExit, match="bench.json not found"):
        load_configuration(tmp_path)


def test_pull_places_the_bench_files_raw_from_the_project_root(tmp_path):
    pull_flights.place_bench_files(tmp_path)
    for name in pull_flights.BENCH_FILES:
        assert (tmp_path / name).read_bytes() == (pull_flights.ROOT / name).read_bytes()


def test_pull_keeps_bench_files_already_in_the_session(tmp_path):
    (tmp_path / "bench.json").write_text("{}", encoding="utf-8")
    pull_flights.place_bench_files(tmp_path)
    assert (tmp_path / "bench.json").read_text(encoding="utf-8") == "{}"


def test_required_files_on_the_sd_card_are_the_vehicles_own():
    assert set(pull_flights.REQUIRED_FILES) == {"vehicle.json", "flight_plan.json", "log.bin"}

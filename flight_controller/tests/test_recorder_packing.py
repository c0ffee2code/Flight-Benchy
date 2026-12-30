"""The recorder's packing call against the record format: every field lands where FIELD_NAMES says.

recorder.py imports machine and os (the SD card), so its record() is exercised here with those stubbed out.
"""
import struct
import sys
import types
from pathlib import Path

import pytest

from core.control import ControlCore
from core.record_format import FIELD_NAMES, RECORD_FMT

SRC = Path(__file__).resolve().parents[1] / "src"


class Collect:
    def __init__(self):
        self.records = []

    def write_bytes(self, data):
        self.records.append(bytes(data))


@pytest.fixture
def recorder_module(monkeypatch):
    for name in ("machine", "sdcard"):
        monkeypatch.setitem(sys.modules, name, types.ModuleType(name))
    sys.modules["machine"].SPI = sys.modules["machine"].Pin = object
    sys.modules["sdcard"].SDCard = object
    sys.path.insert(0, str(SRC / "telemetry"))
    try:
        import recorder
        yield recorder
    finally:
        sys.path.remove(str(SRC / "telemetry"))
        sys.modules.pop("recorder", None)


def test_recorder_packs_the_fields_in_record_order(recorder_module, cfg):
    core = ControlCore(cfg["vehicle"], cfg["flight_plan"])
    for _ in range(3):
        core.step(0.99, 0.1, -0.05, 0.02, 0.3, -0.2, 0.1, 0.004, 5.0)
    sink = Collect()
    telemetry = recorder_module.TelemetryRecorder(1, sink)
    captures = {0: 11, 1: None, 2: 33, 3: 44}
    telemetry.record(1234, 4321, 0.99, 0.1, -0.05, 0.02, 3, 5.5, 2, 1.5, core, 301, 302, 303, 304,
                     captures.get)
    row = dict(zip(FIELD_NAMES, struct.unpack(RECORD_FMT, sink.records[0])))
    assert row["T_MS"] == 1234 and row["DT_US"] == 4321 and row["MAX_DT_US"] == 4321
    assert row["IMU_QJ"] == pytest.approx(-0.05)
    assert row["ROLL_RATE"] == pytest.approx(core.last_roll_rate, rel=1e-6)
    assert row["YAW_RATE"] == pytest.approx(core.last_yaw_rate, rel=1e-6)
    assert row["PITCH_ERR"] == pytest.approx(core.last_pitch_error, rel=1e-6)
    assert row["PITCH_ANG_I"] == pytest.approx(core.pitch_angle_pid.last_i, rel=1e-6, abs=1e-12)
    assert row["ROLL_RATE_SP"] == pytest.approx(core.last_roll_rate_setpoint, rel=1e-6)
    assert row["YAW_RATE_P"] == pytest.approx(core.yaw_rate_pid.last_p, rel=1e-6)
    assert row["YAW_OUT"] == pytest.approx(core.last_yaw_output, rel=1e-6)
    assert (row["M1"], row["M4"]) == (301, 304)
    assert (row["CAPTURE_M1"], row["CAPTURE_M2"], row["CAPTURE_M4"]) == (11, 0, 44)


def test_records_that_cross_a_sector_reach_the_file_unbroken(recorder_module):
    sink = recorder_module.SdSink.__new__(recorder_module.SdSink)  # without the card its __init__ mounts
    written = []
    sink._preallocate_bytes, sink._write_buf = 1 << 20, bytearray(512)
    sink._buf_pos = sink._file_pos = 0
    sink._f = type("File", (), {"write": lambda self, data: written.append(bytes(data))})()
    record = bytearray(168)
    expected = b""
    for i in range(20):
        record[:] = bytes((i + j) % 256 for j in range(168))
        sink.write_bytes(record)
        expected += bytes(record)
    assert b"".join(written) + bytes(sink._write_buf[:sink._buf_pos]) == expected

"""Telemetry record format and eRPM decoding on the PC side (pull_flights.py)."""
import re
import struct
import sys
from pathlib import Path

import pytest

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "pipelines" / "flight-runner" / "scripts"))

import pull_flights  # noqa: E402
from gcr_decode import (  # noqa: E402  (put on sys.path by pull_flights)
    AM32_NOT_RUNNING_DATA12, AM32_NOT_RUNNING_FRAME, GCR_ENCODE_TABLE, crc_inverted,
)


def recorder_record_fmt():
    """_RECORD_FMT as written in recorder.py (which imports machine, so it is read, not imported)."""
    text = (ROOT / "flight_controller" / "src" / "telemetry" / "recorder.py").read_text(encoding="utf-8")
    return re.search(r'^_RECORD_FMT\s*=\s*"([^"]+)"', text, re.MULTILINE).group(1)


def reply_frame(data12):
    """The 21-bit frame the receiver pushes for an AM32 reply carrying data12 (inverse of gcr_decode.decode)."""
    full = (data12 << 4) | crc_inverted(data12)
    gcr = 0
    for shift in (12, 8, 4, 0):
        gcr = (gcr << 5) | GCR_ENCODE_TABLE[(full >> shift) & 0xF]
    # decode() takes decoded20 = data ^ (data >> 1), with the marker bit (0) above the 20 data bits
    data = 0
    previous = 0
    for bit in range(19, -1, -1):
        previous ^= (gcr >> bit) & 1
        data |= previous << bit
    return data


def capture(frame, token=1):
    return frame | token << pull_flights.CAPTURE_FRAME_BITS


def test_pc_record_format_matches_recorder():
    assert pull_flights._LOG_RECORD_FMT == recorder_record_fmt()


def test_csv_header_has_one_column_per_record_field():
    fields = struct.unpack_from(pull_flights._LOG_RECORD_FMT, bytes(pull_flights._LOG_RECORD_SIZE))
    assert len(pull_flights._LOG_CSV_HEADER.split(",")) == len(fields)


def test_reply_frame_helper_matches_the_driver_constant():
    assert reply_frame(AM32_NOT_RUNNING_DATA12) == AM32_NOT_RUNNING_FRAME


def test_no_capture_gives_empty_erpm():
    assert pull_flights.capture_to_erpm(0) == ""


def test_not_running_reply_gives_zero_erpm():
    assert pull_flights.capture_to_erpm(capture(AM32_NOT_RUNNING_FRAME)) == "0"


def test_running_reply_decodes_to_erpm():
    # eperiod = mantissa << exponent = 364 << 3 = 2912 us  ->  60e6 / 2912 = 20604 eRPM
    data12 = (3 << 9) | 364
    assert pull_flights.capture_to_erpm(capture(reply_frame(data12), token=37)) == str(round(60_000_000 / 2912))


def test_corrupt_reply_gives_empty_erpm():
    good = reply_frame((3 << 9) | 364)
    assert pull_flights.capture_to_erpm(capture(good ^ 0b1)) == ""


def test_decoded_csv_row_carries_erpm_columns():
    values = [1000] + [0.0] * 19 + [200, 210, 200, 210, 3, 4] + [
        capture(AM32_NOT_RUNNING_FRAME), 0, capture(reply_frame((3 << 9) | 364)), 0]
    raw = struct.pack(pull_flights._LOG_RECORD_FMT, *values)
    header, row = pull_flights._decode_log_bin(raw).strip().split("\n")
    fields = dict(zip(header.split(","), row.split(",")))
    assert fields["ERPM_M1"] == "0"
    assert fields["ERPM_M2"] == ""
    assert fields["ERPM_M3"] == str(round(60_000_000 / 2912))
    assert fields["M4"] == "210"

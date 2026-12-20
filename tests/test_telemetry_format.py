"""The bench's side of the telemetry record (pull_flights.py): the CSV columns and eRPM decoding."""
import struct
import sys
from pathlib import Path

import pytest

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "pipelines" / "flight-runner" / "scripts"))

import pull_flights  # noqa: E402
from pc import FIELD_NAMES, RECORD_FMT  # noqa: E402  (put on sys.path by pull_flights)
from gcr_decode import (  # noqa: E402  (put on sys.path by pull_flights)
    AM32_NOT_RUNNING_DATA12, AM32_NOT_RUNNING_FRAME, GCR_ENCODE_TABLE, crc_inverted,
)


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


def test_csv_header_matches_the_record_fields():
    """One column per field, in record order; each raw capture is written as that motor's eRPM, each cycle time in ms."""
    expected = [name.replace("CAPTURE_", "ERPM_").replace("DT_US", "DT_MS") for name in FIELD_NAMES]
    assert pull_flights._LOG_CSV_HEADER.split(",") == expected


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
    raw = struct.pack(RECORD_FMT, *values)
    header, row = pull_flights._decode_log_bin(raw).strip().split("\n")
    fields = dict(zip(header.split(","), row.split(",")))
    assert fields["ERPM_M1"] == "0"
    assert fields["ERPM_M2"] == ""
    assert fields["ERPM_M3"] == str(round(60_000_000 / 2912))
    assert fields["M4"] == "210"


def test_cycle_times_are_written_in_ms_with_microsecond_resolution():
    values = [1000] + [0.0] * 19 + [200, 210, 200, 210, 4321, 70_005] + [0, 0, 0, 0]
    header, row = pull_flights._decode_log_bin(struct.pack(RECORD_FMT, *values)).strip().split("\n")
    fields = dict(zip(header.split(","), row.split(",")))
    assert fields["DT_MS"] == "4.321"
    assert fields["MAX_DT_MS"] == "70.005"

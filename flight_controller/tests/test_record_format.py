"""The telemetry record: what is packed with core.record_format comes back through the PC decoder."""
import struct

from core.record_format import FIELD_NAMES, RECORD_FMT, RECORD_SIZE
from pc import decode_records


def record(seed):
    """One record's values, distinct per field and exact in a 32-bit float."""
    floats = [seed + i / 4 - 5 for i in range(33)]
    throttles = [seed + 200 + i for i in range(4)]
    cycle_times_us = [seed + 4000, seed + 70_000]  # a GC pause outruns 16 bits of microseconds
    captures = [0, (seed + 1) << 21 | 0x1ABCD, 0xFFFFFFFF, seed]
    return tuple([seed * 1000] + floats + throttles + cycle_times_us + captures)


def test_record_size_and_one_name_per_field():
    assert RECORD_SIZE == struct.calcsize(RECORD_FMT) == 168
    assert len(FIELD_NAMES) == len(struct.unpack(RECORD_FMT, bytes(RECORD_SIZE)))
    assert len(set(FIELD_NAMES)) == len(FIELD_NAMES)


def test_packed_records_decode_to_the_same_values():
    records = [record(1), record(2), record(3)]
    raw = b"".join(struct.pack(RECORD_FMT, *r) for r in records)
    assert decode_records(raw) == records


def test_trailing_partial_record_is_ignored():
    raw = struct.pack(RECORD_FMT, *record(1)) + bytes(RECORD_SIZE - 1)
    assert decode_records(raw) == [record(1)]
    assert decode_records(bytes(RECORD_SIZE - 1)) == []


def test_whole_zero_records_are_returned():
    rows = decode_records(struct.pack(RECORD_FMT, *record(1)) + bytes(2 * RECORD_SIZE))
    assert len(rows) == 3
    assert not any(rows[1]) and not any(rows[2])

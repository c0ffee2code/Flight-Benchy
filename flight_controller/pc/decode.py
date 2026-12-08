"""Decode the bytes of a log.bin into rows. Imported through the `pc` package, which makes `core` importable."""
import struct

from core.record_format import RECORD_FMT, RECORD_SIZE


def decode_records(raw):
    """One tuple per whole record in raw, with the values in FIELD_NAMES order.

    Trailing bytes short of a whole record are ignored. A whole record of zeros is a record like any other and is
    returned: nothing is filtered by content. The CAPTURE values are returned raw.
    """
    return [struct.unpack_from(RECORD_FMT, raw, i * RECORD_SIZE) for i in range(len(raw) // RECORD_SIZE)]

"""What a PC-side consumer imports from the vehicle (SPEC.md, section 6). CPython only, never deployed.

Put the folder that holds this package on the path, then `from pc import ...`. The flight code's own imports
(`core.*`) resolve against src/, which this package adds to the path itself.
"""
import sys
from pathlib import Path

SRC = str(Path(__file__).resolve().parents[1] / "src")
if SRC not in sys.path:
    sys.path.insert(0, SRC)

from core.control import (  # noqa: E402
    ControlCore, SINK_NONE, SINK_SD, assert_dshot_range, assert_loop_ratio, assert_motor_range, check_telemetry_sink,
)
from core.fuses import read_fuses  # noqa: E402
from core.startup import read_startup, startup_duration_ms  # noqa: E402
from core.record_format import FIELD_NAMES, RECORD_FMT, RECORD_SIZE  # noqa: E402
from start_line import START_PIN as START_LINE_PIN  # noqa: E402
from pc.configuration import check_configuration, source_constant  # noqa: E402
from pc.decode import decode_records  # noqa: E402

__all__ = [
    "ControlCore", "SINK_NONE", "SINK_SD", "assert_dshot_range", "assert_loop_ratio", "assert_motor_range",
    "check_configuration", "check_telemetry_sink", "read_fuses", "read_startup", "source_constant", "startup_duration_ms",
    "START_LINE_PIN",
    "FIELD_NAMES", "RECORD_FMT", "RECORD_SIZE", "decode_records",
]

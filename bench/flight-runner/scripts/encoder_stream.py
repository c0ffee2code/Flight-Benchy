"""
encoder_stream.py -- the wingman's encoder recording on the PC: parse, convert, place on the flight's time axis, merge.

Pure functions, no hardware. The board side is bench/recorder/encoder_recorder.py; its stream format is described
there. The launcher that runs it is record_encoder.py.

Time base: the recorder's t_us counts from the start line's rising edge. The flight Pico reports the ticks_ms at
which it raised that line (line_high_ticks_ms, a fact in meta.txt and in the preflight sweep's output), and every
row it logs carries ticks_ms (T_MS). A sample's flight time is therefore line_high_ticks_ms + t_us / 1000.
"""
import csv
import io
import json
from dataclasses import dataclass, field

import numpy as np

# Mirror of the AS5600 driver's to_degrees() (dependencies/AS5600/driver/as5600.py imports machine, so it cannot be
# imported here); bench/tests/test_encoder_stream.py checks the mirror against the driver's own code for every raw value.
ENCODER_STEPS = 4096
DEG_PER_STEP = 360.0 / ENCODER_STEPS

ENC_COLUMN = "ENC_ROLL"
TIME_COLUMN = "T_MS"
FLIGHT_STREAM_FILE = "encoder_stream.txt"   # the wingman's recording of a flight, in its session folder

# The recorder's sample times come from ticks_diff on ticks_us, valid only within half its 2**30 us period (~536 s).
# A recording is kept below that; check_config.py refuses a flight whose start line would stay high longer.
MAX_RECORD_S = 500
LINE_HIGH_OVERHEAD_S = 60   # start line high beyond duration_s: arming (up to its timeout), settle, prespin, stop
ENCODER_CSV_FILE = "encoder.csv"
LOG_CSV_FILE = "log.csv"
BENCH_FILE = "bench.json"
ENCODER_CSV_HEADER = ("INDEX", "T_MS", "T_US", "RAW", "ENC_ROLL")
REASON_ENDED = "ended"


def wrap_error(err):
    """Shortest signed distance in encoder steps, in [-2048, +2048]."""
    if err > ENCODER_STEPS // 2:
        err -= ENCODER_STEPS
    elif err < -ENCODER_STEPS // 2:
        err += ENCODER_STEPS
    return err


def to_degrees(raw, axis_center, invert):
    """Lever angle in degrees, in encoder convention (positive = M1 end lower) once invert is applied."""
    sign = -1 if invert else 1
    return sign * wrap_error(raw - axis_center) * DEG_PER_STEP


def parse_fields(text):
    """'key=value key=value ...' -> dict; the value of reason= runs to the end of the line."""
    fields = {}
    head, sep, reason = text.partition("reason=")
    for part in head.split():
        key, _, value = part.partition("=")
        fields[key] = int(value) if value.lstrip("-").isdigit() else value
    if sep:
        fields["reason"] = reason.strip()
    return fields


@dataclass
class EncoderStream:
    start: dict | None = None
    end: dict | None = None
    index: list = field(default_factory=list)
    t_us: list = field(default_factory=list)
    raw: list = field(default_factory=list)
    problems: list = field(default_factory=list)

    @property
    def valid(self):
        return not self.problems

    @property
    def missed(self):
        return self.end.get("missed") if self.end else None


def parse_stream(text):
    """Parse the recorder's output (whatever the REPL printed around it is ignored) and list what makes it invalid."""
    stream = EncoderStream()
    for line in text.splitlines():
        line = line.strip()
        if "START " in line and stream.start is None:
            # The raw REPL prints "OK" with no line break right before the program's first line
            stream.start = parse_fields(line[line.index("START ") + len("START "):])
        elif line.startswith("END "):
            stream.end = parse_fields(line[len("END "):])
        elif line.startswith("E ") and stream.end is None:
            parts = line.split()
            if len(parts) != 4:
                stream.problems.append(f"malformed sample line: {line!r}")
                continue
            index, t_us, raw = (int(p) for p in parts[1:])
            stream.index.append(index)
            stream.t_us.append(t_us)
            stream.raw.append(raw)

    if stream.start is None:
        stream.problems.append("no START line: the recorder never ran")
    if stream.end is None:
        stream.problems.append("no END line: the recording was cut off")
    else:
        if stream.end.get("reason") != REASON_ENDED:
            stream.problems.append(f"recording ended with: {stream.end.get('reason')}")
        if stream.end.get("samples") != len(stream.index):
            stream.problems.append(f"END reports {stream.end.get('samples')} samples, {len(stream.index)} received")
    backwards = sum(1 for a, b in zip(stream.t_us, stream.t_us[1:]) if b <= a)
    if backwards:
        # ticks_us wraps (2**30 us, about 537 s on the Pico): a recording that long has no usable time axis
        stream.problems.append(f"{backwards} sample time(s) not increasing")
    gaps = [(a, b) for a, b in zip(stream.index, stream.index[1:]) if b != a + 1]
    if stream.index and stream.index[0] != 0:
        gaps.insert(0, (-1, stream.index[0]))
    if gaps:
        stream.problems.append(f"{len(gaps)} gap(s) in the sample index, first after {gaps[0][0]}")
    if len(stream.index) < 2 and stream.end is not None and stream.end.get("reason") == REASON_ENDED:
        stream.problems.append("fewer than two samples")
    return stream


def flight_times_ms(stream, line_high_ticks_ms):
    """Each sample's time on the flight Pico's ticks_ms axis."""
    return line_high_ticks_ms + np.asarray(stream.t_us, dtype=float) / 1000.0


def angles_deg(stream, axis_center, invert):
    return np.array([to_degrees(r, axis_center, invert) for r in stream.raw], dtype=float)


def interpolate_at(enc_t_ms, enc_deg, t_ms):
    """Encoder angle at each t_ms. Raises ValueError for a time outside the recording."""
    t_ms = np.asarray(t_ms, dtype=float)
    if len(enc_t_ms) < 2:
        raise ValueError("the encoder recording has fewer than two samples")
    outside = (t_ms < enc_t_ms[0]) | (t_ms > enc_t_ms[-1])
    if outside.any():
        raise ValueError(
            f"{int(outside.sum())} row(s) outside the encoder recording "
            f"({enc_t_ms[0]:.1f} .. {enc_t_ms[-1]:.1f} ms), first at {t_ms[outside][0]:.1f} ms")
    return np.interp(t_ms, enc_t_ms, enc_deg)


def encoder_csv(stream, enc_t_ms, enc_deg):
    """The full-rate recording as CSV text."""
    out = io.StringIO()
    writer = csv.writer(out, lineterminator="\n")
    writer.writerow(ENCODER_CSV_HEADER)
    for i, t_ms, t_us, raw, deg in zip(stream.index, enc_t_ms, stream.t_us, stream.raw, enc_deg):
        writer.writerow((i, f"{t_ms:.3f}", t_us, raw, f"{deg:.3f}"))
    return out.getvalue()


def merge_session(folder, line_high_ticks_ms):
    """Merge a pulled session's encoder recording: write encoder.csv and insert ENC_ROLL into log.csv.

    Uses the session's own bench.json (the run's source of truth for the encoder). Returns the recording's facts. Raises
    ValueError when there is no recording, it is incomplete, or it does not cover every logged row; log.csv is
    then left as it was.
    """
    stream_path = folder / FLIGHT_STREAM_FILE
    if not stream_path.exists():
        raise ValueError(f"no {FLIGHT_STREAM_FILE} in the session folder: the flight was not recorded by the wingman")
    stream = parse_stream(stream_path.read_text(encoding="utf-8", errors="replace"))
    if not stream.valid:
        raise ValueError("encoder recording invalid: " + "; ".join(stream.problems))
    encoder = json.loads((folder / BENCH_FILE).read_text(encoding="utf-8"))["encoder"]
    enc_t_ms = flight_times_ms(stream, line_high_ticks_ms)
    enc_deg = angles_deg(stream, encoder["axis_center"], encoder["invert"])
    log_path = folder / LOG_CSV_FILE
    merged = merge_into_log_csv(log_path.read_text(encoding="utf-8"), enc_t_ms, enc_deg)
    (folder / ENCODER_CSV_FILE).write_text(encoder_csv(stream, enc_t_ms, enc_deg), encoding="utf-8")
    log_path.write_text(merged, encoding="utf-8")
    return {"samples": len(stream.index), "missed": stream.missed}


def merge_into_log_csv(log_text, enc_t_ms, enc_deg):
    """log.csv text with ENC_ROLL inserted right after T_MS, the position the flight Pico used to log it in."""
    rows = list(csv.reader(io.StringIO(log_text)))
    if not rows:
        raise ValueError("log.csv is empty")
    header, body = rows[0], rows[1:]
    if ENC_COLUMN in header:
        raise ValueError(f"log.csv already has {ENC_COLUMN}")
    time_col = header.index(TIME_COLUMN)
    angles = interpolate_at(enc_t_ms, enc_deg, [float(r[time_col]) for r in body]) if body else []
    out = io.StringIO()
    writer = csv.writer(out, lineterminator="\n")
    writer.writerow(header[:time_col + 1] + [ENC_COLUMN] + header[time_col + 1:])
    for row, angle in zip(body, angles):
        writer.writerow(row[:time_col + 1] + [f"{angle:.3f}"] + row[time_col + 1:])
    return out.getvalue()

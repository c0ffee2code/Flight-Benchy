"""
record_encoder.py -- record the lever's AS5600 encoder on the wingman for one run.

Run from project root:
  python pipelines/flight-runner/scripts/record_encoder.py --out <file> --max-record-s <s> [--wait-s <s>] [--no-upload]

The wingman (the bench's second Pico 2, found by its unique ID through the DShot bench's wingman_board.py, never by
COM number) runs bench/recorder/encoder_recorder.py: it waits for the flight Pico's start line, samples the encoder
until the line drops, and streams the samples over USB. This script saves that stream as text to --out, prints
"Recording" once the board program is running (run.py waits for it before it starts the flight Pico), and exits
0 when the recording is complete and valid (encoder_stream.parse_stream), 1 otherwise.

The sampling rate is bench.encoder.sample_hz in config.json; the wingman's wiring is below.
"""
import argparse
import json
import sys
import time
from pathlib import Path

import serial

ROOT = Path(__file__).resolve().parents[3]
WINGMAN_TOOLS = ROOT / "dependencies" / "DShot" / "tests" / "bench" / "wingman" / "tools"
START_LINE_DIR = ROOT / "dependencies" / "DShot" / "tests" / "bench" / "wingman" / "main_pico"
sys.path.insert(0, str(WINGMAN_TOOLS))
sys.path.insert(0, str(START_LINE_DIR))
sys.path.insert(0, str(Path(__file__).resolve().parent))
import encoder_stream  # noqa: E402
import start_line  # noqa: E402  (START_PIN only; make() is the flight Pico's)
import wingman_board  # noqa: E402

CONFIG_PATH = ROOT / "config.json"

# The AS5600 on the wingman: I2C bus 0
WINGMAN_ENCODER_SDA = 0
WINGMAN_ENCODER_SCL = 1

BOARD_FILES = [
    ("bench/recorder/encoder_recorder.py", "encoder_recorder.py"),
    ("dependencies/AS5600/driver/as5600.py", "as5600.py"),
]

DEFAULT_WAIT_S = 120          # how long the board waits for the start line
RESET_SETTLE_S = 3            # the wingman's USB re-enumerating after a reset
SERIAL_BAUD = 115200
SERIAL_READ_TIMEOUT_S = 0.2
DEADLINE_MARGIN_S = 10        # on top of wait + record time, before the PC gives up on the board
RECORDING_MARKER = "Recording"


def board_code(period_us, wait_s, max_record_s):
    return ("import encoder_recorder; encoder_recorder.run(sda=%d, scl=%d, sync_pin=%d, period_us=%d, wait_ms=%d, max_record_ms=%d)"
            % (WINGMAN_ENCODER_SDA, WINGMAN_ENCODER_SCL, start_line.START_PIN, period_us, wait_s * 1000, max_record_s * 1000))


def stream_lines(port, code, deadline_s, out_path):
    """Run code in the wingman's raw REPL; save everything it prints to out_path until its END line or the deadline."""
    link = serial.Serial(port, SERIAL_BAUD, timeout=SERIAL_READ_TIMEOUT_S)
    received = bytearray()
    announced = False
    try:
        link.write(b"\x03\x03")
        time.sleep(0.3)
        link.reset_input_buffer()
        link.write(b"\x01")
        time.sleep(0.2)
        link.read_all()
        link.write(code.encode() + b"\x04")
        deadline = time.time() + deadline_s
        with open(out_path, "wb") as out:
            while time.time() < deadline:
                chunk = link.read(4096)
                if not chunk:
                    continue
                received.extend(chunk)
                out.write(chunk)
                if not announced and b"START " in received:
                    print(RECORDING_MARKER + " (waiting for the start line)")
                    announced = True
                end_at = received.rfind(b"\nEND ")
                if end_at != -1 and b"\n" in received[end_at + 1:]:
                    break  # the END line is complete
        link.write(b"\x03")
    finally:
        link.close()
    return received.decode("utf-8", errors="replace")


def main():
    sys.stdout.reconfigure(line_buffering=True)  # run.py waits for the "Recording" line
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--out", required=True)
    parser.add_argument("--max-record-s", type=int, required=True, help="longest time the start line may stay high")
    parser.add_argument("--wait-s", type=int, default=DEFAULT_WAIT_S, help="how long to wait for the start line")
    parser.add_argument("--no-upload", action="store_true")
    args = parser.parse_args()

    cfg = json.loads(CONFIG_PATH.read_text(encoding="utf-8"))
    period_us = 1_000_000 // cfg["bench"]["encoder"]["sample_hz"]

    port = wingman_board.find_port()
    if port is None:
        sys.exit("The wingman Pico (ID %s) is not connected." % wingman_board.WINGMAN_ID)
    print("Wingman on %s" % port)
    wingman_board.check_board(port)
    if not args.no_upload:
        wingman_board.upload(port, BOARD_FILES)
    wingman_board.reset(port)
    time.sleep(RESET_SETTLE_S)
    port = wingman_board.find_port() or port

    out = Path(args.out)
    out.parent.mkdir(parents=True, exist_ok=True)
    text = stream_lines(port, board_code(period_us, args.wait_s, args.max_record_s),
                        args.wait_s + args.max_record_s + DEADLINE_MARGIN_S, out)
    stream = encoder_stream.parse_stream(text)
    print("Saved %s: %d samples, missed=%s, end=%s" % (out, len(stream.index), stream.missed, stream.end))
    for problem in stream.problems:
        print("INVALID: " + problem)
    sys.exit(0 if stream.valid else 1)


if __name__ == "__main__":
    main()

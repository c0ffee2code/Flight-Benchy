"""
preflight.py -- the preflight sweep on its own, outside a flight: after a reassembly, or to put the lever at the start.

  python pipelines/flight-runner/preflight.py

Each motor in turn pushes its lever end down while the wingman records the encoder; the PC then checks that every
motor pushes its own end, that the IMU follows the encoder, and that the lever ends at the start position (the same
stage run.py runs before every flight; preflight_check.py lists the checks). The flight Pico is hard-reset first:
arming needs a fresh interpreter. Needs deploy.py --full on the flight Pico and the wingman connected.

The sweep's files go to tmp/preflight/<time>/. Exit 0 when the preflight passed.
"""
import sys
from datetime import datetime
from pathlib import Path

import run


def main():
    folder = run.ROOT / "tmp" / "preflight" / datetime.now().strftime("%Y-%m-%d_%H-%M-%S")
    folder.mkdir(parents=True)
    if run.record_encoder.wingman_board.find_port() is None:
        sys.exit(f"The wingman Pico (ID {run.record_encoder.wingman_board.WINGMAN_ID}) is not connected.")
    if not run.quiet_hard_reset():
        sys.exit("Hard reset of the flight Pico failed.")
    failure = run.run_preflight(folder)
    print(f"Preflight files: {folder}")
    if failure is not None:
        message, rig_state = failure
        sys.exit(f"Preflight failed ({rig_state}): {message}")
    print("Preflight passed.")


if __name__ == "__main__":
    main()

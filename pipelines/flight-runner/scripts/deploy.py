"""
deploy.py -- upload vehicle.json + flight_plan.json (and optionally all source files) to the Pico, then reset it

Run from project root:
  python pipelines/flight-runner/scripts/deploy.py [--full] [--session NAME]

  (no flag)       Upload vehicle.json + flight_plan.json -- use for config tuning between runs
  --full          Also upload all source files -- use after code changes
  --session NAME  Also upload session_name.txt, the SD folder name of the next flight (set by run.py)

After every upload succeeded, the Pico is hard-reset (mpremote reset). A run
started with `mpremote run` otherwise reuses the previous VM, and every
bidirectional DShot capture then reads zero.

Pico must be connected on COM7. mpremote interrupts any running script on connect.
"""

import subprocess
import sys
import time
from pathlib import Path

PYTHON   = sys.executable
COM_PORT = "COM7"
ROOT     = Path(__file__).resolve().parents[3]

# Time for the Pico's USB to re-enumerate after a reset
RESET_SETTLE_S = 3

SESSION_NAME_FILE = "session_name.txt"

SOURCE_FILES = [
    ("flight_controller/src/flight.py",                       "flight.py"),
    ("flight_controller/src/motors.py",                       "motors.py"),
    ("flight_controller/src/board.py",                        "board.py"),
    ("flight_controller/src/imu.py",                          "imu.py"),
    ("flight_controller/src/imu_axes_check.py",               "imu_axes_check.py"),
    ("flight_controller/src/core/attitude.py",                "core/attitude.py"),
    ("flight_controller/src/core/__init__.py",                "core/__init__.py"),
    ("flight_controller/src/core/control.py",                 "core/control.py"),
    ("flight_controller/src/core/fuses.py",                   "core/fuses.py"),
    ("flight_controller/src/core/startup.py",                 "core/startup.py"),
    ("flight_controller/src/core/pid.py",                     "core/pid.py"),
    ("flight_controller/src/core/mixer.py",                   "core/mixer.py"),
    ("flight_controller/src/core/record_format.py",           "core/record_format.py"),
    ("flight_controller/src/telemetry/recorder.py",           "recorder.py"),
    ("flight_controller/src/telemetry/sdcard.py",             "sdcard.py"),
    ("dependencies/BNO085/src/bno08x.py",                 "bno08x.py"),
    ("dependencies/BNO085/src/i2c.py",                    "i2c.py"),
    ("dependencies/DShot/driver/dshot_pio.py",            "dshot_pio.py"),
    ("dependencies/DShot/driver/motor_group.py",          "motor_group.py"),
    ("dependencies/DShot/driver/capture_mailbox.py",      "capture_mailbox.py"),
    ("dependencies/DShot/driver/gcr_decode.py",           "gcr_decode.py"),
    ("dependencies/DShot/driver/dshot_profiles.py",       "dshot_profiles.py"),
    # Application-side helpers from the DShot bench, used as they are
    ("dependencies/DShot/tests/bench/core1_runner.py",    "core1_runner.py"),
    ("dependencies/DShot/tests/bench/wingman/main_pico/start_line.py", "start_line.py"),
]

# Files earlier layouts left on the Pico. main.py in particular would auto-run after every reset.
# as5600.py: the encoder moved to the wingman (bench recorder); the flight Pico has no encoder.
STALE_REMOTE_FILES = ["main.py", "ui.py", "motor_throttle_group.py", "pcf8523.py", "decode_tally.py", "as5600.py"]

CONFIG_FILES = [
    ("vehicle.json",     "vehicle.json"),
    ("flight_plan.json", "flight_plan.json"),
]


def mpremote(*args, timeout=30):
    return subprocess.run(
        [PYTHON, "-m", "mpremote", "connect", COM_PORT, *args],
        capture_output=True, text=True, timeout=timeout,
    )


def ensure_core_dir():
    """Create :core/ on the Pico if it does not exist (ignore error if it does)."""
    mpremote("fs", "mkdir", ":core", timeout=10)


def remove_stale_files():
    for name in STALE_REMOTE_FILES:
        if mpremote("fs", "rm", f":{name}", timeout=10).returncode == 0:
            print(f"  REMOVED  :{name}")


def upload(local, remote_name, label=None):
    label = label or str(local)
    if not Path(local).exists():
        print(f"  MISSING  {label}")
        return False
    result = mpremote("cp", str(local), f":{remote_name}")
    if result.returncode != 0:
        print(f"  FAIL     {label}: {result.stderr.strip()}")
        return False
    print(f"  OK       {label} -> :{remote_name}")
    return True


def upload_session_name(session):
    tmp = ROOT / "tmp" / SESSION_NAME_FILE
    tmp.parent.mkdir(exist_ok=True)
    tmp.write_text(session + "\n", encoding="utf-8")
    try:
        return upload(tmp, SESSION_NAME_FILE, label=f"{SESSION_NAME_FILE} ({session})")
    finally:
        tmp.unlink()


def hard_reset():
    """Reset the Pico and wait for its USB to come back."""
    result = mpremote("reset", timeout=15)
    time.sleep(RESET_SETTLE_S)
    return result.returncode == 0


def deploy(full=False, session=None):
    """Upload, then reset. Returns True when every upload and the reset succeeded."""
    files = (CONFIG_FILES + SOURCE_FILES) if full else CONFIG_FILES
    mode = "full deploy" if full else "config only"

    print(f"Deploying to Pico on {COM_PORT} ({mode})...")
    if full:
        ensure_core_dir()
        remove_stale_files()
    ok = sum(upload(ROOT / loc, rem, label=loc) for loc, rem in files)
    total = len(files)
    if session is not None:
        total += 1
        ok += upload_session_name(session)
    elif mpremote("fs", "rm", f":{SESSION_NAME_FILE}", timeout=10).returncode == 0:
        # A flight must never reuse an earlier run's name: without one it refuses to start
        print(f"  REMOVED  :{SESSION_NAME_FILE}")
    failed = total - ok

    print(f"\nUploaded {ok}, failed {failed}.")
    if failed:
        return False
    if not hard_reset():
        print("Reset failed.")
        return False
    print("Pico reset.")
    return True


def main():
    args = sys.argv[1:]
    full = "--full" in args
    session = None
    if "--session" in args:
        i = args.index("--session")
        if i + 1 >= len(args):
            sys.exit("--session needs a name")
        session = args[i + 1]
    if not deploy(full=full, session=session):
        sys.exit(1)


if __name__ == "__main__":
    main()

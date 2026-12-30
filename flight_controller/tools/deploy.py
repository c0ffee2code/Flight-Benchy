"""
deploy.py -- check the vehicle's configuration, upload it (and optionally all source files) to the Pico, then reset it

  python flight_controller/tools/deploy.py [--full] [--session NAME]

  (no flag)       Upload vehicle.json + flight_plan.json -- after a change of the configuration
  --full          Also upload all source files -- after a change of the code
  --session NAME  Also upload session_name.txt, the SD folder name of the next recorded flight

The configuration is the vehicle's own, in config/. The drivers are not: the folder that holds the vehicle's folder
provides them, under dependencies/. A configuration the flight program would refuse is refused here, before any upload.

After every upload succeeded, the Pico is hard-reset (mpremote reset). A run started with `mpremote run` otherwise
reuses the previous VM, and every bidirectional DShot capture then reads zero.

The Pico must be connected on COM7. mpremote interrupts any running script on connect.
"""
import json
import subprocess
import sys
import tempfile
import time
from pathlib import Path

VEHICLE  = Path(__file__).resolve().parents[1]
CONFIG   = VEHICLE / "config"
CONSUMER = VEHICLE.parent                 # provides the drivers
DRIVERS  = CONSUMER / "dependencies"

sys.path.insert(0, str(VEHICLE))
from pc.configuration import check_configuration, source_constant  # noqa: E402

PYTHON   = sys.executable
COM_PORT = "COM7"

# Time for the Pico's USB to re-enumerate after a reset
RESET_SETTLE_S = 3

SESSION_NAME_FILE = "session_name.txt"

# (path under src/, name on the Pico)
VEHICLE_FILES = [
    ("flight.py",              "flight.py"),
    ("motors.py",              "motors.py"),
    ("core1_runner.py",        "core1_runner.py"),
    ("start_line.py",          "start_line.py"),
    ("board.py",               "board.py"),
    ("imu.py",                 "imu.py"),
    ("imu_axes_check.py",      "imu_axes_check.py"),
    ("core/__init__.py",       "core/__init__.py"),
    ("core/attitude.py",       "core/attitude.py"),
    ("core/control.py",        "core/control.py"),
    ("core/fuses.py",          "core/fuses.py"),
    ("core/startup.py",        "core/startup.py"),
    ("core/pid.py",            "core/pid.py"),
    ("core/mixer.py",          "core/mixer.py"),
    ("core/record_format.py",  "core/record_format.py"),
    ("telemetry/recorder.py",  "recorder.py"),
    ("telemetry/sdcard.py",    "sdcard.py"),
]

# (path under dependencies/, name on the Pico)
MOTOR_GROUP_FILE = "DShot/driver/motor_group.py"
DRIVER_FILES = [
    ("BNO085/src/bno08x.py",            "bno08x.py"),
    ("BNO085/src/i2c.py",               "i2c.py"),
    ("DShot/driver/dshot_pio.py",       "dshot_pio.py"),
    (MOTOR_GROUP_FILE,                  "motor_group.py"),
    ("DShot/driver/capture_mailbox.py", "capture_mailbox.py"),
    ("DShot/driver/gcr_decode.py",      "gcr_decode.py"),
    ("DShot/driver/dshot_profiles.py",  "dshot_profiles.py"),
]

CONFIG_FILES = ["vehicle.json", "flight_plan.json"]

# Files earlier layouts left on the Pico. main.py in particular would auto-run after every reset.
STALE_REMOTE_FILES = ["main.py", "ui.py", "motor_throttle_group.py", "pcf8523.py", "decode_tally.py", "as5600.py"]


def config_uploads():
    """(local path, name on the Pico) of the configuration files."""
    return [(CONFIG / name, name) for name in CONFIG_FILES]


def source_uploads():
    """(local path, name on the Pico) of the vehicle's code and its drivers."""
    return ([(VEHICLE / "src" / local, remote) for local, remote in VEHICLE_FILES]
            + [(DRIVERS / local, remote) for local, remote in DRIVER_FILES])


def driver_throttle_limits():
    """(lowest, highest) non-zero throttle the motor driver accepts, read from its source."""
    source = (DRIVERS / MOTOR_GROUP_FILE).read_text(encoding="utf-8")
    return source_constant("MIN_THROTTLE", source), source_constant("THROTTLE_CEILING", source)


def longest_arming_ms():
    """The longest a flight waits for its ESCs to arm: the driver's arming window plus the margin in src/motors.py.

    Read from both sources, neither of which can be imported on the PC.
    """
    window = source_constant("DEFAULT_ARM_DURATION_MS", (DRIVERS / MOTOR_GROUP_FILE).read_text(encoding="utf-8"))
    margin = source_constant("ARM_TIMEOUT_MARGIN_MS", (VEHICLE / "src" / "motors.py").read_text(encoding="utf-8"))
    return window + margin


def configuration_problem():
    """Why the flight program would refuse the configuration files, or None when it would accept them."""
    try:
        vehicle, flight_plan = [json.loads(path.read_text(encoding="utf-8")) for path, _ in config_uploads()]
        check_configuration(vehicle, flight_plan, *driver_throttle_limits())
    except KeyError as e:
        return f"missing key {e}"
    except (ValueError, OSError) as e:
        return f"{type(e).__name__}: {e}"
    return None


def mpremote(*args, timeout=30):
    return subprocess.run(
        [PYTHON, "-m", "mpremote", "connect", COM_PORT, *args],
        capture_output=True, text=True, encoding="utf-8", errors="replace", timeout=timeout,
    )


def ensure_core_dir():
    """Create :core/ on the Pico if it does not exist (ignore error if it does)."""
    mpremote("fs", "mkdir", ":core", timeout=10)


def remove_stale_files():
    for name in STALE_REMOTE_FILES:
        if mpremote("fs", "rm", f":{name}", timeout=10).returncode == 0:
            print(f"  REMOVED  :{name}")


def upload(local, remote_name, label):
    if not local.exists():
        print(f"  MISSING  {label}")
        return False
    result = mpremote("cp", str(local), f":{remote_name}")
    if result.returncode != 0:
        print(f"  FAIL     {label}: {result.stderr.strip()}")
        return False
    print(f"  OK       {label} -> :{remote_name}")
    return True


def upload_session_name(session):
    with tempfile.TemporaryDirectory() as folder:
        path = Path(folder) / SESSION_NAME_FILE
        path.write_text(session + "\n", encoding="utf-8")
        return upload(path, SESSION_NAME_FILE, f"{SESSION_NAME_FILE} ({session})")


def hard_reset():
    """Reset the Pico and wait for its USB to come back."""
    result = mpremote("reset", timeout=15)
    time.sleep(RESET_SETTLE_S)
    return result.returncode == 0


def deploy(full=False, session=None):
    """Check, upload, then reset. Returns True when the configuration is valid and every upload and the reset succeeded."""
    problem = configuration_problem()
    if problem is not None:
        print(f"Configuration refused, nothing uploaded: {problem}")
        return False

    files = config_uploads() + (source_uploads() if full else [])
    print(f"Deploying to Pico on {COM_PORT} ({'full deploy' if full else 'config only'})...")
    if full:
        ensure_core_dir()
        remove_stale_files()
    ok = sum(upload(local, remote, local.name) for local, remote in files)
    total = len(files)
    if session is not None:
        total += 1
        ok += upload_session_name(session)
    elif mpremote("fs", "rm", f":{SESSION_NAME_FILE}", timeout=10).returncode == 0:
        # A recorded flight must never reuse an earlier run's name: without one it refuses to start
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
    session = None
    if "--session" in args:
        i = args.index("--session")
        if i + 1 >= len(args):
            sys.exit("--session needs a name")
        session = args[i + 1]
    if not deploy(full="--full" in args, session=session):
        sys.exit(1)


if __name__ == "__main__":
    main()

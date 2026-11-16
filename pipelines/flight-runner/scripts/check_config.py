"""
check_config.py -- validate src/config.json on the PC, before anything is loaded into the Pico.

Run from project root:
  python pipelines/flight-runner/scripts/check_config.py

Applies the same checks the Pico would, so a config that would be refused is
refused here, before any deploy, reset or motor spin:
  - session.duration_s is set
  - ControlCore accepts the config (base_throttle +/- rate output_limit inside [throttle_min, throttle_max])
  - [throttle_min, throttle_max] lies inside the throttles the DShot driver accepts

The driver's limits are read from its source (motor_group.py imports
micropython and cannot be imported on the PC), so they are never copied here.
Exit code 0 = valid; 1 = invalid, with the reason on stdout.
"""
import json
import re
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[3]
sys.path.insert(0, str(ROOT / "src"))

from core.control import ControlCore, assert_dshot_range  # noqa: E402

CONFIG_PATH = ROOT / "src" / "config.json"
MOTOR_GROUP_PATH = ROOT / "dependencies" / "DShot" / "driver" / "motor_group.py"


def driver_constant(name, source):
    match = re.search(r"^\s*" + name + r"\s*=\s*(\d+)\s*$", source, re.MULTILINE)
    if match is None:
        raise ValueError(f"{name} not found in {MOTOR_GROUP_PATH.name}")
    return int(match.group(1))


def dshot_limits():
    """(MIN_THROTTLE, THROTTLE_CEILING) as the DShot driver defines them."""
    source = MOTOR_GROUP_PATH.read_text(encoding="utf-8")
    return driver_constant("MIN_THROTTLE", source), driver_constant("THROTTLE_CEILING", source)


def validate(cfg, floor, ceiling):
    """Raise ValueError naming the first problem; return None when the config is valid."""
    if cfg.get("session", {}).get("duration_s") is None:
        raise ValueError("session.duration_s is null -- set a duration before running a flight")
    ControlCore(cfg)
    motor = cfg["vehicle"]["motor"]
    assert_dshot_range(motor["throttle_min"], motor["throttle_max"], floor, ceiling)


def main():
    try:
        cfg = json.loads(CONFIG_PATH.read_text(encoding="utf-8"))
        validate(cfg, *dshot_limits())
    except (ValueError, KeyError, OSError) as e:
        kind = "missing key" if isinstance(e, KeyError) else type(e).__name__
        print(f"ERROR: src/config.json refused ({kind}): {e}")
        sys.exit(1)
    print(f"OK  duration_s={cfg['session']['duration_s']}s  setpoint={cfg['session']['setpoint']}")


if __name__ == "__main__":
    main()

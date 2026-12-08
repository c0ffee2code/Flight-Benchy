"""
check_config.py -- validate the configuration files on the PC, before anything is loaded into the Pico.

Run from project root:
  python pipelines/flight-runner/scripts/check_config.py

The configuration is three files at the project root: vehicle.json, flight_plan.json and bench.json.
Applies the same checks the Pico would, so a config that would be refused is
refused here, before any deploy, reset or motor spin:
  - flight_plan.duration_s is set
  - ControlCore accepts vehicle.json and flight_plan.json (base_throttle +/- rate output_limit inside [throttle_min, throttle_max])
  - [throttle_min, throttle_max] lies inside the throttles the DShot driver accepts
  - the flight log settings (vehicle.telemetry) are sane
  - vehicle.telemetry.sink is "sd": the vehicle also accepts "none", but a bench run pulls log.bin from the card
  - bench.json has what the encoder recorder on the wingman and the PC merge need

The driver's limits are read from its source (motor_group.py imports
micropython and cannot be imported on the PC), so they are never copied here.
Exit code 0 = valid; 1 = invalid, with the reason on stdout.
"""
import json
import re
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[3]
sys.path.insert(0, str(Path(__file__).resolve().parent))
import encoder_stream  # noqa: E402
import vehicle_path  # noqa: E402,F401  (makes the vehicle's `pc` package importable)
from pc import ControlCore, assert_dshot_range, check_telemetry_sink, SINK_SD  # noqa: E402

CONFIG_NAMES = ("vehicle", "flight_plan", "bench")   # each is <name>.json at the project root
MOTOR_GROUP_PATH = ROOT / "dependencies" / "DShot" / "driver" / "motor_group.py"

ENCODER_COUNTS = 4096          # AS5600: 12-bit angle
ENCODER_MAX_SAMPLE_HZ = 1000   # a chosen bound, not a measured limit of the recorder


def load_config(root=ROOT):
    """The three configuration files from root, keyed by file name without extension."""
    return {name: json.loads((root / (name + ".json")).read_text(encoding="utf-8")) for name in CONFIG_NAMES}


def driver_constant(name, source):
    match = re.search(r"^\s*" + name + r"\s*=\s*(\d+)\s*$", source, re.MULTILINE)
    if match is None:
        raise ValueError(f"{name} not found in {MOTOR_GROUP_PATH.name}")
    return int(match.group(1))


def dshot_limits():
    """(MIN_THROTTLE, THROTTLE_CEILING) as the DShot driver defines them."""
    source = MOTOR_GROUP_PATH.read_text(encoding="utf-8")
    return driver_constant("MIN_THROTTLE", source), driver_constant("THROTTLE_CEILING", source)


def validate_bench(cfg):
    """Raise ValueError unless bench.json has what the encoder recorder and the PC merge need."""
    bench = cfg["bench"]
    encoder = bench["encoder"]
    if not isinstance(bench["start_angle_deg"], (int, float)):
        raise ValueError("bench.json start_angle_deg must be a number")
    if not isinstance(encoder["axis_center"], int) or not 0 <= encoder["axis_center"] < ENCODER_COUNTS:
        raise ValueError(f"bench.json encoder.axis_center must be an integer in [0, {ENCODER_COUNTS})")
    if not isinstance(encoder["invert"], bool):
        raise ValueError("bench.json encoder.invert must be true or false")
    if not isinstance(encoder["sample_hz"], int) or not 0 < encoder["sample_hz"] <= ENCODER_MAX_SAMPLE_HZ:
        raise ValueError(f"bench.json encoder.sample_hz must be an integer in (0, {ENCODER_MAX_SAMPLE_HZ}]")


def validate(cfg, floor, ceiling):
    """Raise ValueError naming the first problem; return None when the config is valid."""
    duration_s = cfg["flight_plan"].get("duration_s")
    if duration_s is None:
        raise ValueError("flight_plan.duration_s is null -- set a duration before running a flight")
    longest_s = encoder_stream.MAX_RECORD_S - encoder_stream.LINE_HIGH_OVERHEAD_S
    if duration_s > longest_s:
        raise ValueError(f"flight_plan.duration_s={duration_s} is longer than the wingman's encoder recording allows "
                         f"({longest_s} s)")
    ControlCore(cfg["vehicle"], cfg["flight_plan"])
    motor = cfg["vehicle"]["motor"]
    assert_dshot_range(motor["throttle_min"], motor["throttle_max"], floor, ceiling)
    telemetry = cfg["vehicle"]["telemetry"]
    if telemetry["sample_every"] < 1 or telemetry["preallocate_bytes"] < 0:
        raise ValueError("vehicle.telemetry: sample_every must be >= 1 and preallocate_bytes >= 0")
    sink = check_telemetry_sink(cfg["vehicle"])
    if sink != SINK_SD:
        raise ValueError(f'vehicle.telemetry.sink is "{sink}": a bench run pulls log.bin from the SD card, '
                         f'so it needs "{SINK_SD}"')
    validate_bench(cfg)


def main():
    try:
        cfg = load_config()
        validate(cfg, *dshot_limits())
    except (ValueError, KeyError, OSError) as e:
        kind = "missing key" if isinstance(e, KeyError) else type(e).__name__
        print(f"ERROR: configuration refused ({kind}): {e}")
        sys.exit(1)
    print(f"OK  duration_s={cfg['flight_plan']['duration_s']}s  setpoint={cfg['flight_plan']['setpoint']}")


if __name__ == "__main__":
    main()

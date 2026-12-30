"""The checks a configuration has to pass before it reaches the Pico: the flight program's own, run on the PC."""
import re

from core.control import ControlCore, assert_dshot_range, check_telemetry_sink, read_duration_s
from core.fuses import read_fuses
from core.startup import read_startup


def source_constant(name, source):
    """The integer that source code assigns to name, plain (NAME = 2000) or through const() (NAME = const(2000)).

    For limits in modules that cannot be imported on the PC: read from the source, they are never copied.
    """
    match = re.search(r"^\s*" + name + r"\s*=\s*(?:const\()?(\d+)\)?\s*(?:#.*)?$", source, re.MULTILINE)
    if match is None:
        raise ValueError(f"{name} not found in the source")
    return int(match.group(1))


def check_configuration(vehicle, flight_plan, throttle_floor, throttle_ceiling):
    """Raise ValueError or KeyError naming the first problem the flight program would refuse.

    throttle_floor and throttle_ceiling are the limits of the motor driver the vehicle is deployed with.
    """
    ControlCore(vehicle, flight_plan)
    read_duration_s(flight_plan)
    read_startup(vehicle)
    read_fuses(vehicle)
    motor = vehicle["motor"]
    assert_dshot_range(motor["throttle_min"], motor["throttle_max"], throttle_floor, throttle_ceiling)
    telemetry = vehicle["telemetry"]
    if telemetry["sample_every"] < 1 or telemetry["preallocate_bytes"] < 0:
        raise ValueError("vehicle.telemetry: sample_every must be >= 1 and preallocate_bytes >= 0")
    check_telemetry_sink(vehicle)

"""The motor start-up between arming and the control loop, and the vehicle.json section that sets it. Hardware-free.

Start-up: all motors idle at throttle_min for settle_ms, then ramp to the base throttle in steps of ramp_step every
ramp_step_ms, then dwell for dwell_ms before the control loop opens. With the base throttle not above throttle_min there
is no ramp and no dwell. The settle absorbs the ESCs' stagger in start time, the ramp limits the inrush current, the
dwell lets the motors reach a steady speed.
"""

STARTUP_KEYS = ("settle_ms", "ramp_step", "ramp_step_ms", "dwell_ms")


def read_startup(vehicle):
    """(settle_ms, ramp_step, ramp_step_ms, dwell_ms) from vehicle.json's startup section.

    Raises KeyError when a key is missing, ValueError when one is not an integer in range: ramp_step and ramp_step_ms
    positive, settle_ms and dwell_ms zero or more.
    """
    startup = vehicle["startup"]
    values = tuple(startup[key] for key in STARTUP_KEYS)
    for key, value in zip(STARTUP_KEYS, values):
        if not isinstance(value, int) or isinstance(value, bool):
            raise ValueError("Config: startup.{}({}) must be an integer".format(key, value))
    settle_ms, ramp_step, ramp_step_ms, dwell_ms = values
    if ramp_step <= 0 or ramp_step_ms <= 0:
        raise ValueError("Config: startup.ramp_step({}) and startup.ramp_step_ms({}) must be positive".format(
            ramp_step, ramp_step_ms))
    if settle_ms < 0 or dwell_ms < 0:
        raise ValueError("Config: startup.settle_ms({}) and startup.dwell_ms({}) must not be negative".format(
            settle_ms, dwell_ms))
    return values


def ramp_throttles(throttle_min, base, ramp_step):
    """The throttles of the ramp, in order: throttle_min, then ramp_step higher each time, ending exactly on base.

    Empty when base is not above throttle_min.
    """
    if base <= throttle_min:
        return []
    steps = list(range(throttle_min, base, ramp_step))
    steps.append(base)
    return steps


def startup_duration_ms(vehicle):
    """How long the start-up takes after arming, in ms: settle, every ramp step, and the dwell when there is a ramp."""
    settle_ms, ramp_step, ramp_step_ms, dwell_ms = read_startup(vehicle)
    motor = vehicle["motor"]
    ramp = ramp_throttles(motor["throttle_min"], motor["base_throttle"], ramp_step)
    return settle_ms + len(ramp) * ramp_step_ms + (dwell_ms if ramp else 0)

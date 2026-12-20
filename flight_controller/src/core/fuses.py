"""Fuses the flight loop checks, and the vehicle.json section that sets them. Hardware-free.

A fuse raises FuseTripped when its condition holds; the flight program's finally stops the motors. The caller
passes the time in, together with the clock's difference function (utime.ticks_diff on the Pico, which handles
the wrap of the tick counter), so the fuses run unchanged in the PC's tests.
"""


class FuseTripped(RuntimeError):
    pass


def plain_ticks_diff(later, earlier):
    """later - earlier, for a clock that does not wrap (the PC's tests)."""
    return later - earlier


def read_fuses(vehicle):
    """(imu_stale_ms, grv_stale_ms, control_direction_trip_ticks) from vehicle.json's fuses section.

    Raises KeyError when a key is missing, ValueError when one is not a positive integer.
    """
    fuses = vehicle["fuses"]
    values = (fuses["imu_stale_ms"], fuses["grv_stale_ms"], fuses["control_direction_trip_ticks"])
    for name, value in zip(("imu_stale_ms", "grv_stale_ms", "control_direction_trip_ticks"), values):
        if not isinstance(value, int) or isinstance(value, bool) or value <= 0:
            raise ValueError("Config: fuses.{}({}) must be a positive integer".format(name, value))
    return values


class FuseReportStaleness:
    """Trips when a sensor report has not arrived for longer than stale_ms.

    update() takes the host time at which the newest report arrived; check() compares it with now.
    """

    def __init__(self, report_name, stale_ms, now_ms, ticks_diff=plain_ticks_diff):
        self.report_name = report_name
        self.stale_ms    = stale_ms
        self.ticks_diff  = ticks_diff
        self.last_ms     = now_ms

    def update(self, report_ms):
        self.last_ms = report_ms

    def check(self, now_ms):
        if self.ticks_diff(now_ms, self.last_ms) > self.stale_ms:
            raise FuseTripped("{} stale: no report for >{}ms".format(self.report_name, self.stale_ms))


class FuseControlDirection:
    """Trips when the angle error does not shrink while the angle loop's output is saturated, for trip_ticks outer ticks.

    Saturated output that fails to shrink the error means the control direction is wrong: an inverted sign, a
    disconnected motor, or severely detuned gains. An output_limit of None disables the fuse. One fuse per angle loop.
    """

    def __init__(self, axis_name, output_limit, trip_ticks):
        self.axis_name    = axis_name
        self.output_limit = output_limit
        self.trip_ticks   = trip_ticks
        self.counter      = 0
        self.prev_err     = 0.0

    def update(self, rate_setpoint, ang_err_abs):
        if self.output_limit and abs(rate_setpoint) >= self.output_limit:
            if ang_err_abs >= self.prev_err:
                self.counter += 1
            else:
                self.counter = 0
            if self.counter >= self.trip_ticks:
                raise FuseTripped("{} control direction: error diverging under saturated output".format(self.axis_name))
        else:
            self.counter = 0
        self.prev_err = ang_err_abs

"""The X-quad's mixer and its mix table from vehicle.json. Hardware-free."""
MIX_AXES = ("roll", "pitch", "yaw")
QUAD_MOTOR_COUNT = 4


def read_quad_mix(vehicle):
    """The X-quad's mix table from vehicle.json mixer.motors: one (roll, pitch, yaw) factor triple per motor, in motor order.

    A factor is +1 when raising that motor's throttle turns the body positively about the axis (roll: right side down,
    pitch: nose up, yaw: nose right), -1 when it turns it negatively. The factors follow from where each motor sits and
    which way its propeller spins. Raises KeyError when missing, ValueError unless there are four motors, every factor
    is +1 or -1, and every axis has two motors of each sign (so the collective throttle adds no torque).
    """
    motors = vehicle["mixer"]["motors"]
    if len(motors) != QUAD_MOTOR_COUNT:
        raise ValueError("Config: mixer.motors must list {} motors, got {}".format(QUAD_MOTOR_COUNT, len(motors)))
    table = tuple(tuple(motor[axis] for axis in MIX_AXES) for motor in motors)
    for factors in table:
        for factor in factors:
            if factor not in (-1, 1) or isinstance(factor, bool):
                raise ValueError("Config: mixer factor {} must be +1 or -1".format(factor))
    for i, axis in enumerate(MIX_AXES):
        if sum(factors[i] for factors in table) != 0:
            raise ValueError("Config: mixer.{} factors must be two +1 and two -1".format(axis))
    return table


class QuadXMixer:
    """Four motors of an X-quad: each gets the base throttle plus its mix factors times the three axes' outputs."""

    def __init__(self, table, throttle_base, throttle_min, throttle_max):
        self.table = table
        self.throttle_base = throttle_base
        self.throttle_min = throttle_min
        self.throttle_max = throttle_max

    def compute(self, roll, pitch, yaw):
        """(m1, m2, m3, m4) throttles, each clamped to [throttle_min, throttle_max].

        Each motor's command is truncated towards zero before it is added to the base, so
        a fraction never shifts the collective in one direction.
        """
        base, low, high = self.throttle_base, self.throttle_min, self.throttle_max
        t = self.table
        m1 = max(low, min(high, base + int(t[0][0] * roll + t[0][1] * pitch + t[0][2] * yaw)))
        m2 = max(low, min(high, base + int(t[1][0] * roll + t[1][1] * pitch + t[1][2] * yaw)))
        m3 = max(low, min(high, base + int(t[2][0] * roll + t[2][1] * pitch + t[2][2] * yaw)))
        m4 = max(low, min(high, base + int(t[3][0] * roll + t[3][1] * pitch + t[3][2] * yaw)))
        return m1, m2, m3, m4

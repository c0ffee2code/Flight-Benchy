"""Hardware-free cascaded control of the X-quad, and the configuration checks the vehicle and its consumers share.

The vehicle is the drone flying free: three axes, upward thrust, an X frame. A test rig may hold some axes still; the
controller does not know which.

Conventions, all in the body's axes (x forward, y right, z down): roll is positive with the right side down, pitch
positive with the nose up, yaw positive with the nose turning right (clockwise seen from above). Rates are positive in
the same senses. Every error is setpoint minus measurement, and a positive loop output asks for a positive turn about
its axis; which motors give that turn is the mix table's business (core/mixer.py). The IMU's mounting is the only
other sign in the chain (core/attitude.py, read_body_from_imu). There are no further sign settings.

Roll and pitch: an angle loop over a rate loop each. Yaw is held by its rate loop only, at zero rate: the game
rotation vector has no magnetometer, so its yaw drifts and is no angle to hold. flight_plan.setpoint.yaw_deg is not
used.
"""
from math import degrees

from core.attitude import quaternion_to_euler_deg, read_body_from_imu, to_body
from core.mixer import QuadXMixer, read_quad_mix
from core.pid import PID

SINK_SD   = "sd"    # telemetry is recorded on the SD card
SINK_NONE = "none"  # no card: telemetry is not recorded


def check_telemetry_sink(vehicle):
    """The telemetry sink vehicle.json names. Raises ValueError unless it is SINK_SD or SINK_NONE.

    The key is required: a missing one raises KeyError. There is no default and no fallback, so a card
    that fails to mount aborts a run instead of leaving it silently unrecorded.
    """
    sink = vehicle["telemetry"]["sink"]
    if sink not in (SINK_SD, SINK_NONE):
        raise ValueError(
            'Config: telemetry.sink({}) is neither "{}" nor "{}"'.format(sink, SINK_SD, SINK_NONE))
    return sink


def assert_integer_throttles(motor_cfg):
    """Raise ValueError unless every throttle in vehicle.json's motor section is an integer.

    400.0 passes every range check and fails only in the ramp or in the driver, when the motors already turn.
    """
    for key in ("base_throttle", "throttle_min", "throttle_max"):
        value = motor_cfg[key]
        if not isinstance(value, int) or isinstance(value, bool):
            raise ValueError("Config: motor.{}({}) must be an integer".format(key, value))


def read_duration_s(flight_plan):
    """The flight's duration in seconds from flight_plan.json, None for no limit.

    Raises KeyError when it is missing, ValueError when it is neither null nor a positive number.
    """
    duration_s = flight_plan["duration_s"]
    if duration_s is None:
        return None
    if not isinstance(duration_s, (int, float)) or isinstance(duration_s, bool) or duration_s <= 0:
        raise ValueError("Config: duration_s({}) must be a positive number or null".format(duration_s))
    return duration_s


def assert_motor_range(base, output_limit, throttle_min, throttle_max):
    """Raise ValueError if base +/- output_limit falls outside [throttle_min, throttle_max].

    Called at ControlCore init time so config errors surface before any motor movement. output_limit is the most
    any one motor can be moved off the base: for the X-quad, the sum of the three rate loops' output limits.
    """
    if base + output_limit > throttle_max:
        raise ValueError(
            "Config: base_throttle({}) + output_limit({}) > throttle_max({})".format(
                base, output_limit, throttle_max))
    if base - output_limit < throttle_min:
        raise ValueError(
            "Config: base_throttle({}) - output_limit({}) < throttle_min({})".format(
                base, output_limit, throttle_min))


def assert_loop_ratio(rate_hz, angle_hz):
    """Raise ValueError unless the rate loop's frequency is a whole multiple of the angle loop's.

    The angle loop runs once every rate_hz // angle_hz rate cycles; a remainder would make the angle loop run at a
    frequency the configuration does not state.
    """
    if angle_hz <= 0 or rate_hz <= 0:
        raise ValueError(
            "Config: loop frequencies must be positive: rate({}) angle({})".format(rate_hz, angle_hz))
    if rate_hz % angle_hz != 0:
        raise ValueError(
            "Config: rate frequency_hz({}) is not a whole multiple of angle frequency_hz({})".format(
                rate_hz, angle_hz))


def assert_dshot_range(throttle_min, throttle_max, floor, ceiling):
    """Raise ValueError if [throttle_min, throttle_max] is not inside the range the motor driver accepts.

    floor and ceiling are the driver's lowest non-zero throttle and its highest accepted throttle.
    The driver raises on any value outside them instead of clamping, so a config that could
    command one must be refused before the motors are armed, not in the middle of a flight.
    """
    if throttle_min < floor:
        raise ValueError(
            "Config: throttle_min({}) < DShot floor({})".format(throttle_min, floor))
    if throttle_max > ceiling:
        raise ValueError(
            "Config: throttle_max({}) > DShot ceiling({})".format(throttle_max, ceiling))
    if throttle_min > throttle_max:
        raise ValueError(
            "Config: throttle_min({}) > throttle_max({})".format(throttle_min, throttle_max))


MS_PER_S = 1000.0
YAW_RATE_SETPOINT = 0.0


def make_pid(cfg):
    return PID(kp=cfg["kp"], ki=cfg["ki"], kd=cfg["kd"], iterm_limit=cfg["iterm_limit"],
               output_limit=cfg["output_limit"])


def pick(axis, x, y, z):
    """x, y or z for axis 0, 1 or 2: the mounting's remap, without building a tuple in the control loop."""
    if axis == 0:
        return x
    if axis == 1:
        return y
    return z


class ControlCore:
    """Cascaded PID for the X-quad. Call step() once per inner-loop cycle with raw IMU inputs.

    Post-step state is readable via the last_* attributes and the PID objects.
    """

    def __init__(self, vehicle, flight_plan):
        loops     = vehicle["loops"]
        rate_hz   = loops["rate"]["frequency_hz"]
        angle_hz  = loops["angle"]["frequency_hz"]
        motor_cfg = vehicle["motor"]
        setpoint  = flight_plan["setpoint"]

        assert_integer_throttles(motor_cfg)
        assert_loop_ratio(rate_hz, angle_hz)
        self.outer_ticks = rate_hz // angle_hz
        self.actuator_lag_s = vehicle["feedforward"]["actuator_lag_ms"] / MS_PER_S
        self.mounting = read_body_from_imu(vehicle)
        (self.x_axis, self.x_sign), (self.y_axis, self.y_sign), (self.z_axis, self.z_sign) = self.mounting
        self.roll_setpoint = setpoint["roll_deg"]
        self.pitch_setpoint = setpoint["pitch_deg"]

        self.roll_angle_pid  = make_pid(loops["angle"]["pid"]["roll"])
        self.pitch_angle_pid = make_pid(loops["angle"]["pid"]["pitch"])
        self.roll_rate_pid   = make_pid(loops["rate"]["pid"]["roll"])
        self.pitch_rate_pid  = make_pid(loops["rate"]["pid"]["pitch"])
        self.yaw_rate_pid    = make_pid(loops["rate"]["pid"]["yaw"])

        # Every motor takes +-1 of each axis's output: the worst case is all three at their limits at once
        limits = [pid.output_limit for pid in (self.roll_rate_pid, self.pitch_rate_pid, self.yaw_rate_pid)]
        if any(limit is None for limit in limits):
            raise ValueError("Config: every rate loop needs an output_limit")
        assert_motor_range(motor_cfg["base_throttle"], sum(limits),
                           motor_cfg["throttle_min"], motor_cfg["throttle_max"])

        self.mixer = QuadXMixer(read_quad_mix(vehicle), motor_cfg["base_throttle"],
                                motor_cfg["throttle_min"], motor_cfg["throttle_max"])

        self.outer_counter = 0
        self.outer_elapsed_s = 0.0  # measured time since the angle loops last ran: their dt

        # Post-step state, updated before step() returns; scalars, so a cycle builds no tuples
        self.last_roll = 0.0                 # degrees, updated on outer ticks
        self.last_pitch = 0.0
        self.last_yaw = 0.0
        self.last_roll_rate = 0.0            # deg/s
        self.last_pitch_rate = 0.0
        self.last_yaw_rate = 0.0
        self.last_roll_error = 0.0           # angle errors with the feedforward lead, outer ticks
        self.last_pitch_error = 0.0
        self.last_roll_rate_setpoint = 0.0
        self.last_pitch_rate_setpoint = 0.0
        self.last_roll_output = 0.0
        self.last_pitch_output = 0.0
        self.last_yaw_output = 0.0
        self.last_is_outer = False

    def attitude(self, iqr, iqi, iqj, iqk):
        """Roll, pitch and yaw in degrees of the body, from the game rotation vector in the IMU's axes."""
        bx, by, bz = to_body(self.mounting, iqi, iqj, iqk)
        return quaternion_to_euler_deg(iqr, bx, by, bz)

    def body_rates(self, gx_rad, gy_rad, gz_rad):
        """Roll, pitch and yaw rate in deg/s, from the gyroscope's readings in rad/s in the IMU's axes."""
        bx, by, bz = to_body(self.mounting, gx_rad, gy_rad, gz_rad)
        return degrees(bx), degrees(by), degrees(bz)

    def step(self, iqr, iqi, iqj, iqk, gx_rad, gy_rad, gz_rad, dt_s, grv_lag_ms):
        """One control cycle. Returns (m1, m2, m3, m4) throttle commands.

        iqr/iqi/iqj/iqk : game rotation vector quaternion components, IMU axes
        gx_rad/gy_rad/gz_rad : calibrated gyroscope readings in rad/s, IMU axes
        dt_s : measured seconds since the last call; the angle loops use the sum since their previous run
        grv_lag_ms : measured report lag of the rotation vector, added to the fixed actuator lag as the
            feedforward lead: each angle is extrapolated by its rate times the lead.
        """
        roll_rate = degrees(self.x_sign * pick(self.x_axis, gx_rad, gy_rad, gz_rad))
        pitch_rate = degrees(self.y_sign * pick(self.y_axis, gx_rad, gy_rad, gz_rad))
        yaw_rate = degrees(self.z_sign * pick(self.z_axis, gx_rad, gy_rad, gz_rad))

        self.outer_counter += 1
        self.outer_elapsed_s += dt_s
        is_outer = self.outer_counter >= self.outer_ticks
        if is_outer:
            self.outer_counter = 0
            roll, pitch, yaw = quaternion_to_euler_deg(
                iqr,
                self.x_sign * pick(self.x_axis, iqi, iqj, iqk),
                self.y_sign * pick(self.y_axis, iqi, iqj, iqk),
                self.z_sign * pick(self.z_axis, iqi, iqj, iqk))
            lead_s = grv_lag_ms / MS_PER_S + self.actuator_lag_s
            roll_error = self.roll_setpoint - (roll + roll_rate * lead_s)
            pitch_error = self.pitch_setpoint - (pitch + pitch_rate * lead_s)
            self.last_roll_rate_setpoint = self.roll_angle_pid.compute(roll_error, self.outer_elapsed_s)
            self.last_pitch_rate_setpoint = self.pitch_angle_pid.compute(pitch_error, self.outer_elapsed_s)
            self.outer_elapsed_s = 0.0
            self.last_roll = roll
            self.last_pitch = pitch
            self.last_yaw = yaw
            self.last_roll_error = roll_error
            self.last_pitch_error = pitch_error

        roll_out = self.roll_rate_pid.compute(self.last_roll_rate_setpoint - roll_rate, dt_s, measurement=roll_rate)
        pitch_out = self.pitch_rate_pid.compute(self.last_pitch_rate_setpoint - pitch_rate, dt_s,
                                                measurement=pitch_rate)
        yaw_out = self.yaw_rate_pid.compute(YAW_RATE_SETPOINT - yaw_rate, dt_s, measurement=yaw_rate)

        self.last_roll_rate = roll_rate
        self.last_pitch_rate = pitch_rate
        self.last_yaw_rate = yaw_rate
        self.last_roll_output = roll_out
        self.last_pitch_output = pitch_out
        self.last_yaw_output = yaw_out
        self.last_is_outer = is_outer
        return self.mixer.compute(roll_out, pitch_out, yaw_out)

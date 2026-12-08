from math import degrees, atan2

from core.pid import PID
from core.mixer import LeverMixer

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


def assert_motor_range(base, output_limit, throttle_min, throttle_max):
    """Raise ValueError if base +/- output_limit falls outside [throttle_min, throttle_max].

    Called at ControlCore init time so config errors surface before any motor movement.
    """
    if base + output_limit > throttle_max:
        raise ValueError(
            "Config: base_throttle({}) + output_limit({}) > throttle_max({})".format(
                base, output_limit, throttle_max))
    if base - output_limit < throttle_min:
        raise ValueError(
            "Config: base_throttle({}) - output_limit({}) < throttle_min({})".format(
                base, output_limit, throttle_min))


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


class ControlCore:
    """Hardware-free cascaded PID control logic for the lever bench.

    Owns all sign conversions, loop scheduling, and motor mixing.
    Call step() once per inner-loop cycle with raw IMU inputs.
    Post-step state is readable via last_* attributes and the pid/mixer objects.
    """

    def __init__(self, vehicle, flight_plan):
        """
        vehicle : dict
            Contents of vehicle.json.
        flight_plan : dict
            Contents of flight_plan.json.
        """
        rate_hz   = vehicle["loops"]["rate"]["frequency_hz"]
        angle_hz  = vehicle["loops"]["angle"]["frequency_hz"]
        apid_cfg  = vehicle["loops"]["angle"]["pid"]
        rpid_cfg  = vehicle["loops"]["rate"]["pid"]
        motor_cfg = vehicle["motor"]
        ff_cfg    = vehicle["feedforward"]
        orient    = vehicle["sensor_orientation"]
        signs     = vehicle["signs"]

        self._outer_ticks    = rate_hz // angle_hz
        self.outer_period_s  = self._outer_ticks / rate_hz  # float division
        self._actuator_lag_s = ff_cfg["actuator_lag_ms"] / 1000.0
        self._setpoint       = flight_plan["setpoint"]["roll_deg"]
        self._imu_sign      = -1 if orient["imu_invert"] else 1

        self._gyro_sign  = int(signs["gyro_sign"])
        self._ff_sign    = int(signs["ff_sign"])
        self._err_sign   = int(signs["err_sign"])
        self._mixer_sign = int(signs["mixer_sign"])

        rate_output_limit = rpid_cfg.get("output_limit")
        if rate_output_limit is not None:
            assert_motor_range(
                motor_cfg["base_throttle"], rate_output_limit,
                motor_cfg["throttle_min"], motor_cfg["throttle_max"],
            )

        self.angle_pid = PID(
            kp=apid_cfg["kp"],
            ki=apid_cfg["ki"],
            kd=apid_cfg["kd"],
            iterm_limit=apid_cfg["iterm_limit"],
            output_limit=apid_cfg["output_limit"],
        )
        self.rate_pid = PID(
            kp=rpid_cfg["kp"],
            ki=rpid_cfg["ki"],
            kd=rpid_cfg["kd"],
            iterm_limit=rpid_cfg["iterm_limit"],
            output_limit=rpid_cfg["output_limit"],
        )
        self.mixer = LeverMixer(
            throttle_base=motor_cfg["base_throttle"],
            throttle_min=motor_cfg["throttle_min"],
            throttle_max=motor_cfg["throttle_max"],
        )

        # Loop state
        self._outer_counter = 0
        self._rate_setpoint = 0.0

        # Post-step telemetry state (updated before step() returns)
        self.last_gyro_x        = 0.0
        self.last_ang_err       = 0.0
        self.last_rate_setpoint = 0.0
        self.last_rate_error    = 0.0
        self.last_output        = 0.0
        self.last_is_outer      = False

    def imu_roll(self, iqr, iqi):
        """Roll angle in degrees, encoder convention, from the game rotation vector's real and i components.

        The one conversion from raw IMU values to the angle the controller acts on; the PC's preflight
        check uses it too, so the sweep is judged on exactly what the controller sees.
        """
        return self._imu_sign * degrees(2.0 * atan2(iqi, iqr))

    def gyro_rate(self, raw_gx_rad):
        """Roll rate in deg/s as the controller uses it, from the gyroscope's x reading in rad/s."""
        return self._gyro_sign * self._imu_sign * degrees(raw_gx_rad)

    def step(self, iqr, iqi, iqj, iqk, raw_gx_rad, dt_s, grv_lag_ms):
        """One control cycle. Returns (m1, m2, m3, m4) throttle commands.

        raw_gx_rad : gyroscope x reading from the IMU driver, in rad/s
        iqr/iqi/iqj/iqk : game rotation vector quaternion components
        dt_s : elapsed seconds since last call
        grv_lag_ms : measured per-cycle GRV report lag (BNO08x SH-2 sensor report
            delay field, datasheet S1.3.5.3 "Timestamping" — sample-to-host latency).
            Combined with the fixed actuator_lag_s (ESC/motor response, not
            observable from the IMU) to extrapolate the current angle.

        All last_* attributes are updated before returning.
        """
        gyro_x = self.gyro_rate(raw_gx_rad)

        self._outer_counter += 1
        is_outer = self._outer_counter >= self._outer_ticks
        if is_outer:
            self._outer_counter = 0
            imu_roll = self.imu_roll(iqr, iqi)
            lead_s = grv_lag_ms / 1000.0 + self._actuator_lag_s
            feedforward_roll = (imu_roll + self._ff_sign * gyro_x * lead_s) - self._setpoint
            ang_err = self._err_sign * feedforward_roll
            self.last_ang_err = ang_err
            self._rate_setpoint = self.angle_pid.compute(ang_err, self.outer_period_s)

        rate_error = self._rate_setpoint - gyro_x
        output = self.rate_pid.compute(rate_error, dt_s, measurement=gyro_x)
        m1, m2, m3, m4 = self.mixer.compute(self._mixer_sign * output)

        self.last_gyro_x        = gyro_x
        self.last_rate_setpoint = self._rate_setpoint
        self.last_rate_error    = rate_error
        self.last_output        = output
        self.last_is_outer      = is_outer

        return m1, m2, m3, m4


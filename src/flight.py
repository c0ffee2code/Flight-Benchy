from micropython import const
from machine import I2C, Pin
import utime
import ujson
import gc
import sys

from as5600 import AS5600, to_degrees
from bno08x import BNO08X, SensorResetError
from i2c import BNO08X_I2C
from motor_group import MotorGroup
from decode_tally import SpinWatch
from core.control import ControlCore, assert_dshot_range
from recorder import TelemetryRecorder, SdSink
import motors
import start_line

# =====================================================
# Pin assignments
# =====================================================
# I2C bus 0 — sensors (AS5600 encoder + BNO085 IMU)
PIN_I2C0_SDA   = const(0)
PIN_I2C0_SCL   = const(1)

# BNO085 IMU control
PIN_IMU_RST    = const(2)
PIN_IMU_INT    = const(3)

# DShot motors: GPIO 6-9, defined in motors.py
# Start/end line to the wingman: GPIO 15, defined in start_line.py

# SD card breakout — SPI0
PIN_SD_MISO    = const(16)
PIN_SD_CS      = const(17)
PIN_SD_SCK     = const(18)
PIN_SD_MOSI    = const(19)

# =====================================================
# Constants
# =====================================================
MS_PER_S          = const(1000)  # milliseconds per second — used for ms<->s conversions throughout

GC_INTERVAL_MS     = const(800)   # minimum gap between gc.collect() calls in the control loop
IMU_POLL_US        = const(500)   # yield when update_sensors() returns 0 (no new IMU data)
IMU_STALE_MS       = const(100)   # ms without any IMU packet before aborting
CTRL_DIR_TRIP_TICKS   = const(50)   # outer ticks saturated+diverging before abort (~0.5s at 100Hz)
SENSOR_COH_WARMUP_TICKS = const(200) # outer ticks before coherence fuse activates (~2s at 100Hz)
SENSOR_COH_THRESHOLD    = const(300) # coherence accumulator trip value (positive = wrong signs)
MOTOR_SPIN_LIMIT_MS     = const(2000) # commanded to spin with no real eRPM for longer than this -> abort

SESSION_NAME_FILE = "session_name.txt"  # uploaded by the PC with each deploy; names the SD session folder
OUTCOME_COMPLETED = "completed"
OUTCOME_ABORTED   = "aborted: "         # an aborted outcome starts with this; the reason follows

# =====================================================
# Hardware
# =====================================================
i2c = I2C(0, scl=Pin(PIN_I2C0_SCL), sda=Pin(PIN_I2C0_SDA), freq=400_000)
encoder = AS5600(i2c=i2c)

def load_config():
    with open("config.json") as f:
        return ujson.load(f)

# =====================================================
# Time conversion helpers
# =====================================================
def ms_to_s(ms):
    return ms / MS_PER_S

def s_to_ms(s):
    return int(s * MS_PER_S)

def hz_to_period_ms(hz):
    return MS_PER_S // hz

# =====================================================
# State helpers
# =====================================================

def enable_imu_reports(imu, grv_hz, imu_hz):
    """Enable GRV and calibrated gyro reports and activate the Motion Engine.

    Enables GRV (outer angle loop) and calibrated gyro (inner rate loop) at their
    respective rates, then calls begin_calibration() to activate ME for all three
    sensors (accel, gyro, mag) and load saved DCD from flash.

    Without begin_calibration(), ME stays inactive after every power-on regardless
    of previously saved DCD, and accuracy=0 on all readings for the entire session.

    TODO: add an accuracy gate after this call -- poll imu.game_quaternion until
    accuracy >= 2 before proceeding to arming. ME converges within a few
    seconds when DCD is fresh and the sensor is held still, but there is currently
    no explicit wait. The 5s motor settle in settle_motors() provides incidental time
    but does not check accuracy.
    """
    imu.game_quaternion.enable(hertz=grv_hz)
    imu.gyro.enable(hertz=imu_hz)
    for attempt in range(3):
        try:
            imu.begin_calibration()
            return
        except RuntimeError:
            if attempt == 2:
                raise
            utime.sleep_ms(500)

def settle_motors(group, runner, motor_spin, throttle_min):
    """Idle all motors at throttle_min, then wait.

    The settle delay absorbs the 0.25-0.5s ESC start-time stagger so all motors
    reach steady idle before the ramp begins.
    """
    settle_ms = 5000
    group.set_all_throttles([throttle_min] * group.motor_count)
    motors.wait_ms(runner, settle_ms, motor_spin.check)

def prespin_motors(group, runner, motor_spin, throttle_min, base):
    """Ramp all motors from throttle_min to base in steps, then dwell.

    10-unit increments every 100 ms limit inrush current so the supply stays live
    through the ramp. 1 s dwell lets motors reach steady RPM before the control
    loop opens and applies differential thrust.
    """
    if base <= throttle_min:
        return
    step_ms       = 100   # delay between throttle increments
    dwell_ms      = 1000  # wait after reaching base before control loop opens
    throttle_step = 10    # throttle units added per ramp step
    for t in range(throttle_min, base + throttle_step, throttle_step):
        v = min(t, base)
        group.set_all_throttles([v] * group.motor_count)
        motors.wait_ms(runner, step_ms, motor_spin.check)
    motors.wait_ms(runner, dwell_ms, motor_spin.check)

def read_session_name():
    """The session name the PC chose. Raises OSError when there is none: every session is named by the PC."""
    with open(SESSION_NAME_FILE) as f:
        name = f.read().strip()
    if not name:
        raise OSError(SESSION_NAME_FILE + " is empty")
    return name

def check_throttle_range(cfg):
    """Refuse a config whose throttle range the motor driver would reject mid-flight."""
    motor_cfg = cfg["vehicle"]["motor"]
    assert_dshot_range(motor_cfg["throttle_min"], motor_cfg["throttle_max"],
                       MotorGroup.MIN_THROTTLE, MotorGroup.THROTTLE_CEILING)

def abort_reason(exc):
    """One line naming the error type and its message."""
    return "{}: {}".format(type(exc).__name__, exc)

def init_session(cfg, sink, session_name):
    """Open a recording session and return TelemetryRecorder."""
    sink.init_session(session_name)
    telemetry = TelemetryRecorder(cfg["bench"]["telemetry"]["sample_every"], sink=sink)
    telemetry.begin_session()
    return telemetry

class FuseImuStaleness:
    """Raises RuntimeError if no new gyro data arrives within stale_ms milliseconds."""

    def __init__(self, stale_ms):
        self.stale_ms = stale_ms
        self.last_host_ts = utime.ticks_ms()

    def update(self, host_ts_ms):
        self.last_host_ts = host_ts_ms

    def check(self):
        if utime.ticks_diff(utime.ticks_ms(), self.last_host_ts) > self.stale_ms:
            raise RuntimeError("FuseImuStaleness: no packet for >{}ms".format(self.stale_ms))


class FuseControlDirection:
    """Raises RuntimeError if error diverges while angle PID output is saturated.

    Saturated output that fails to shrink the error means the control direction is wrong:
    inverted sign, disconnected motor, or severely detuned gains.
    """

    def __init__(self, output_limit, trip_ticks):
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
                raise RuntimeError("FuseControlDirection: error diverging under saturated output")
        else:
            self.counter = 0
        self.prev_err = ang_err_abs


class FuseSensorCoherence:
    """Raises RuntimeError if gyro and encoder rate signs are incoherent.

    Under the correct sign contract gyro_x = -phi_dot, so gyro_x * delta_enc <= 0 always.
    A positive accumulator beyond threshold means one of the signs is flipped.
    """

    def __init__(self, warmup_ticks, threshold):
        self.warmup_ticks = warmup_ticks
        self.threshold    = threshold
        self.warmup       = 0
        self.acc_sum      = 0.0
        self.prev_enc     = 0.0

    def update(self, gyro_x, enc_angle):
        if self.warmup < self.warmup_ticks:
            self.warmup += 1
            self.prev_enc = enc_angle
            return
        self.acc_sum += gyro_x * (enc_angle - self.prev_enc)
        self.prev_enc = enc_angle
        if self.acc_sum > self.threshold:
            raise RuntimeError("FuseSensorCoherence: gyro/encoder sign mismatch (sum={:.0f})".format(self.acc_sum))


class FuseMotorSpin:
    """Raises RuntimeError if a motor commanded to spin decodes no real eRPM for limit_ms.

    Each check decodes the newest capture of one motor, in turn, so the decode
    cost stays at one per check (decoding is too slow to do for every motor every
    cycle). A real eRPM is a CRC-valid reply other than AM32's "not running".
    A capture is not proof that the ESC replied -- a silent ESC lets the receiver
    capture the driver's own frame, which can pass the CRC -- so this catches a
    motor that reports "not running" or nothing usable, not every silent ESC.
    """

    def __init__(self, group, limit_ms):
        self.group    = group
        self.watches  = [SpinWatch(limit_ms, MotorGroup.MIN_THROTTLE) for _ in range(group.motor_count)]
        self.last     = [0] * group.motor_count
        self.next     = 0
        self.start_ms = utime.ticks_ms()

    def check(self, now_ms):
        group     = self.group
        throttles = group.throttles  # read without copying; each element is written atomically
        elapsed   = utime.ticks_diff(now_ms, self.start_ms)

        i = self.next
        self.next = (i + 1) % group.motor_count
        capture = group.raw_telemetry(i)
        if capture is not None and capture != self.last[i]:
            self.last[i] = capture
            reply = group.decode_telemetry(i, capture)
            if reply["crc_ok"] and not reply["not_running"]:
                self.watches[i].note_spin(elapsed)

        for m in range(group.motor_count):
            watch = self.watches[m]
            watch.note_throttle(throttles[m], elapsed)
            if watch.tripped(throttles[m], elapsed):
                raise RuntimeError("FuseMotorSpin: motor {} throttle={}: no real eRPM for {}ms > limit={}ms".format(
                    m + 1, throttles[m], watch.stuck_ms(throttles[m], elapsed), watch.limit_ms))


def stabilize(core, group, runner, telemetry, imu, cfg, motor_spin, duration_ms=None):
    """Run cascaded PID control loop until duration_ms elapses.

    Inner (rate) loop runs on sensor data delivery: each iteration calls update_sensors()
    first; if no new report is available the cycle is skipped (500us yield, continue).
    Outer (angle) loop runs every outer_ticks confirmed inner cycles at angle_loop_hz.
    duration_ms=None means run indefinitely — cut power to stop.
    """
    axis_center = cfg["bench"]["encoder"]["axis_center"]
    enc_sign    = -1 if cfg["bench"]["sensor_orientation"]["encoder_invert"] else 1

    imu.update_sensors()  # flush initial packets
    run_start_ms  = utime.ticks_ms()
    prev_ms       = run_start_ms
    last_gc_ms    = run_start_ms
    last_gyro_ts  = 0.0  # sentinel; first real gyro packet (sensor_ts_ms > 0) always looks new

    capture    = group.raw_telemetry  # latest raw capture per motor; decoded on the PC, not here
    imu_stale  = FuseImuStaleness(IMU_STALE_MS)
    ctrl_dir   = FuseControlDirection(core.angle_pid.output_limit, CTRL_DIR_TRIP_TICKS)
    sensor_coh = FuseSensorCoherence(SENSOR_COH_WARMUP_TICKS, SENSOR_COH_THRESHOLD)

    while True:
        if duration_ms is not None and utime.ticks_diff(utime.ticks_ms(), run_start_ms) >= duration_ms:
            break

        if imu.update_sensors() == 0:
            imu_stale.check()
            utime.sleep_us(IMU_POLL_US)
            continue

        g = imu.gyro.get()
        if g.sensor_ts_ms == last_gyro_ts:
            imu_stale.check()  # packet arrived but no new gyro — still enforce staleness
            continue

        now_ms = utime.ticks_ms()
        imu_stale.update(g.host_ts_ms)
        last_gyro_ts = g.sensor_ts_ms
        dt_ms  = utime.ticks_diff(now_ms, prev_ms)
        prev_ms = now_ms

        gx = g.data[0]
        grv = imu.game_quaternion.get()
        iqr, iqi, iqj, iqk = grv.data
        grv_lag_ms  = imu.bno_start_diff(grv.host_ts_ms) - grv.sensor_ts_ms
        gyro_lag_ms = imu.bno_start_diff(g.host_ts_ms)   - g.sensor_ts_ms

        m1, m2, m3, m4 = core.step(iqr, iqi, iqj, iqk, gx, ms_to_s(dt_ms), grv_lag_ms)
        group.set_all_throttles([m1, m2, m3, m4])

        enc_angle = enc_sign * to_degrees(encoder.read_raw_angle(), axis_center)

        telemetry.record(
            now_ms, dt_ms,
            enc_angle,
            iqr, iqi, iqj, iqk, grv.accuracy, grv_lag_ms,
            core.last_gyro_x, g.accuracy, gyro_lag_ms,
            core.last_ang_err,
            core.angle_pid.last_p, core.angle_pid.last_i, core.angle_pid.last_d,
            core.last_rate_setpoint,
            core.last_rate_error, core.rate_pid.last_p, core.rate_pid.last_i, core.rate_pid.last_d,
            core.last_output, m1, m2, m3, m4,
            capture(0) or 0, capture(1) or 0, capture(2) or 0, capture(3) or 0,
        )

        if core.last_is_outer:
            if utime.ticks_diff(now_ms, last_gc_ms) >= GC_INTERVAL_MS:
                gc.collect()
                last_gc_ms = now_ms

            motors.check_runner(runner)
            motor_spin.check(now_ms)
            ctrl_dir.update(core.last_rate_setpoint, abs(core.last_ang_err))
            sensor_coh.update(core.last_gyro_x, enc_angle)

# =====================================================
# Entry point
# =====================================================
class FlightAborted(Exception):
    pass

def print_summary(outcome, facts):
    print("=== Summary ===")
    print("Outcome: " + outcome)
    for key, value in facts.items():
        print("{}: {}".format(key, value))
    print("=== Flight completed ===" if outcome == OUTCOME_COMPLETED else "=== Flight aborted ===")

def run():
    """One flight, started by the PC. Prints facts and the outcome; raises FlightAborted when aborted.

    The Pico reports, the PC judges: nothing here decides more than whether the
    flight ran to its end. Whatever happens, the motors are stopped in finally.
    """
    print("=== Flight ===")
    outcome   = OUTCOME_COMPLETED
    telemetry = None
    sd_sink   = None
    group     = None
    runner    = None
    line      = None
    facts     = {}
    try:
        cfg = load_config()
        check_throttle_range(cfg)
        core = ControlCore(cfg)
        session_name = read_session_name()

        line = start_line.make()
        sd_sink = SdSink(
            sck=PIN_SD_SCK,
            mosi=PIN_SD_MOSI,
            miso=PIN_SD_MISO,
            cs=PIN_SD_CS,
            preallocate_bytes=cfg["bench"]["telemetry"]["preallocate_bytes"],
        )
        telemetry = init_session(cfg, sd_sink, session_name)
        print("Session: " + sd_sink.path)

        imu = BNO08X_I2C(
            i2c,
            address=0x4A,
            reset_pin=Pin(PIN_IMU_RST, Pin.OUT),
            int_pin=Pin(PIN_IMU_INT, Pin.IN, Pin.PULL_UP),
        )
        enable_imu_reports(imu, cfg["vehicle"]["loops"]["angle"]["frequency_hz"], cfg["vehicle"]["loops"]["rate"]["frequency_hz"])

        group, runner = motors.start_motors()
        line.value(1)
        facts["line_high_ticks_ms"] = utime.ticks_ms()
        arm_ms = motors.arm_group(group, runner)
        facts["arm_ms"] = arm_ms
        print("Armed after {}ms.".format(arm_ms))

        motor_cfg = cfg["vehicle"]["motor"]
        motor_spin = FuseMotorSpin(group, MOTOR_SPIN_LIMIT_MS)
        settle_motors(group, runner, motor_spin, motor_cfg["throttle_min"])
        prespin_motors(group, runner, motor_spin, motor_cfg["throttle_min"], motor_cfg["base_throttle"])
        duration_s = cfg["session"]["duration_s"]

        stabilize(core,
                  group,
                  runner,
                  telemetry,
                  imu,
                  cfg,
                  motor_spin,
                  duration_ms=s_to_ms(duration_s) if duration_s is not None else None)

    except BaseException as e:  # KeyboardInterrupt (mpremote Ctrl-C) included: the motors must still stop
        outcome = OUTCOME_ABORTED + abort_reason(e)
        sys.print_exception(e)
        if telemetry is not None:
            telemetry.write_crash_log(e)

    finally:
        if group is not None:
            exited = motors.stop_motors(group, runner)
            facts["schedule_behind_count"] = runner.schedule_behind_count
            if not exited:
                reason = "Core 1 loop did not stop before deactivate()"
                if outcome == OUTCOME_COMPLETED:
                    outcome = OUTCOME_ABORTED + reason
                else:
                    outcome = outcome + "; " + reason
        if line is not None:
            line.value(0)
        if sd_sink is not None and sd_sink.path is not None:
            try:
                sd_sink.write_meta(outcome, facts)
            except Exception:
                pass  # the console summary below still carries the outcome
        if telemetry is not None:
            telemetry.end_session()
        elif sd_sink is not None:
            sd_sink.close()
        print_summary(outcome, facts)

    if outcome != OUTCOME_COMPLETED:
        raise FlightAborted(outcome)

if __name__ == '__main__':
    try:
        run()
    except FlightAborted:
        sys.exit(1)  # the summary above already carries the reason

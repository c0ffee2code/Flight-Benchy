from micropython import const
import utime
import ujson
import gc
import sys

from bno08x import BNO08X, SensorResetError
from motor_group import MotorGroup
from core.control import ControlCore, assert_dshot_range, check_telemetry_sink, SINK_SD
from core.fuses import FuseReportStaleness, FuseControlDirection, read_fuses
from core.startup import read_startup, ramp_throttles
from recorder import TelemetryRecorder, SdSink, BlackholeSink
from imu import bring_up_imu
import motors
import start_line

# =====================================================
# Pin assignments
# =====================================================
# I2C bus and BNO085 IMU pins: board.py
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
US_PER_S          = const(1_000_000)

GC_INTERVAL_MS     = const(800)   # minimum gap between gc.collect() calls in the control loop
IMU_POLL_US        = const(500)   # yield when update_sensors() returns 0 (no new IMU data)

VEHICLE_FILE      = "vehicle.json"      # uploaded by the PC with each deploy
FLIGHT_PLAN_FILE  = "flight_plan.json"  # uploaded by the PC with each deploy
SESSION_NAME_FILE = "session_name.txt"  # uploaded by the PC for a recorded run; names the SD session folder
OUTCOME_COMPLETED = "completed"
OUTCOME_ABORTED   = "aborted: "         # an aborted outcome starts with this; the reason follows

# =====================================================
# Hardware
# =====================================================
def load_json(path):
    with open(path) as f:
        return ujson.load(f)

# =====================================================
# Time conversion helpers
# =====================================================
def s_to_ms(s):
    return int(s * MS_PER_S)

# =====================================================
# State helpers
# =====================================================

def make_imu(vehicle):
    """The BNO085 with GRV and calibrated gyro running at the loop rates in vehicle.json."""
    loops = vehicle["loops"]
    return bring_up_imu(loops["angle"]["frequency_hz"], loops["rate"]["frequency_hz"])

def start_up_motors(group, runner, vehicle):
    """Settle all motors at throttle_min, ramp them to the base throttle, dwell (core/startup.py, vehicle.json startup)."""
    settle_ms, ramp_step, ramp_step_ms, dwell_ms = read_startup(vehicle)
    motor_cfg = vehicle["motor"]
    group.set_all_throttles([motor_cfg["throttle_min"]] * group.motor_count)
    motors.wait_ms(runner, settle_ms)
    ramp = ramp_throttles(motor_cfg["throttle_min"], motor_cfg["base_throttle"], ramp_step)
    for throttle in ramp:
        group.set_all_throttles([throttle] * group.motor_count)
        motors.wait_ms(runner, ramp_step_ms)
    if ramp:
        motors.wait_ms(runner, dwell_ms)  # the dwell belongs to the ramp: no ramp, no dwell

def read_session_name():
    """The session name the PC chose. Raises OSError when there is none: every recorded session is named by the PC."""
    with open(SESSION_NAME_FILE) as f:
        name = f.read().strip()
    if not name:
        raise OSError(SESSION_NAME_FILE + " is empty")
    return name

def check_throttle_range(vehicle):
    """Refuse a vehicle configuration whose throttle range the motor driver would reject mid-flight."""
    motor_cfg = vehicle["motor"]
    assert_dshot_range(motor_cfg["throttle_min"], motor_cfg["throttle_max"],
                       MotorGroup.MIN_THROTTLE, MotorGroup.THROTTLE_CEILING)

def abort_reason(exc):
    """One line naming the error type and its message."""
    return "{}: {}".format(type(exc).__name__, exc)

def make_sd_sink(vehicle):
    """Mount the SD card. Raises OSError when it cannot be mounted."""
    return SdSink(
        sck=PIN_SD_SCK,
        mosi=PIN_SD_MOSI,
        miso=PIN_SD_MISO,
        cs=PIN_SD_CS,
        preallocate_bytes=vehicle["telemetry"]["preallocate_bytes"],
    )

def init_session(vehicle, sink, session_name):
    """Open a recording session and return TelemetryRecorder."""
    sink.init_session(session_name)
    telemetry = TelemetryRecorder(vehicle["telemetry"]["sample_every"], sink=sink)
    telemetry.begin_session()
    return telemetry

def stabilize(core, group, runner, telemetry, imu, fuse_settings, duration_ms=None):
    """Run cascaded PID control loop until duration_ms elapses.

    Inner (rate) loop runs on sensor data delivery: each iteration calls update_sensors()
    first; if no new report is available the cycle is skipped (500us yield, continue).
    Outer (angle) loop runs every outer_ticks confirmed inner cycles at angle_loop_hz.
    duration_ms=None means run indefinitely — cut power to stop.
    fuse_settings is read_fuses(vehicle). The gyro's staleness is checked on every cycle, the game rotation
    vector's on outer ticks: the angle loop must not keep acting on a frozen quaternion while the gyro lives on.
    """
    imu.update_sensors()  # flush initial packets
    run_start_ms  = utime.ticks_ms()
    prev_us       = utime.ticks_us()  # the cycle's dt in microseconds: whole ms would quantise a ~4 ms cycle to 3 or 4
    last_gc_ms    = run_start_ms
    last_gyro_ts  = 0.0  # sentinel; first real gyro packet (sensor_ts_ms > 0) always looks new

    capture    = group.raw_telemetry  # latest raw capture per motor; decoded on the PC, not here
    imu_stale_ms, grv_stale_ms, ctrl_dir_trip_ticks = fuse_settings
    imu_stale  = FuseReportStaleness("IMU", imu_stale_ms, run_start_ms, utime.ticks_diff)
    grv_stale  = FuseReportStaleness("game rotation vector", grv_stale_ms, run_start_ms, utime.ticks_diff)
    roll_dir   = FuseControlDirection("roll", core.roll_angle_pid.output_limit, ctrl_dir_trip_ticks)
    pitch_dir  = FuseControlDirection("pitch", core.pitch_angle_pid.output_limit, ctrl_dir_trip_ticks)

    while True:
        if duration_ms is not None and utime.ticks_diff(utime.ticks_ms(), run_start_ms) >= duration_ms:
            break

        if imu.update_sensors() == 0:
            imu_stale.check(utime.ticks_ms())
            utime.sleep_us(IMU_POLL_US)
            continue

        g = imu.gyro.get()
        if g.sensor_ts_ms == last_gyro_ts:
            imu_stale.check(utime.ticks_ms())  # packet arrived but no new gyro — still enforce staleness
            continue

        now_us = utime.ticks_us()
        now_ms = utime.ticks_ms()
        imu_stale.update(g.host_ts_ms)
        last_gyro_ts = g.sensor_ts_ms
        dt_us  = utime.ticks_diff(now_us, prev_us)
        prev_us = now_us

        gx, gy, gz = g.data
        grv = imu.game_quaternion.get()
        grv_stale.update(grv.host_ts_ms)
        iqr, iqi, iqj, iqk = grv.data
        grv_lag_ms  = imu.bno_start_diff(grv.host_ts_ms) - grv.sensor_ts_ms
        gyro_lag_ms = imu.bno_start_diff(g.host_ts_ms)   - g.sensor_ts_ms

        throttles = core.step(iqr, iqi, iqj, iqk, gx, gy, gz, dt_us / US_PER_S, grv_lag_ms)
        group.set_all_throttles(throttles)  # the tuple as step() returned it: no list built per cycle
        m1, m2, m3, m4 = throttles

        telemetry.record(now_ms, dt_us, iqr, iqi, iqj, iqk, grv.accuracy, grv_lag_ms, g.accuracy, gyro_lag_ms,
                         core, m1, m2, m3, m4, capture)

        if core.last_is_outer:
            if utime.ticks_diff(now_ms, last_gc_ms) >= GC_INTERVAL_MS:
                gc.collect()
                last_gc_ms = now_ms

            motors.check_runner(runner)
            grv_stale.check(now_ms)
            roll_dir.update(core.last_roll_rate_setpoint, abs(core.last_roll_error))
            pitch_dir.update(core.last_pitch_rate_setpoint, abs(core.last_pitch_error))

# =====================================================
# Entry point
# =====================================================
class FlightAborted(Exception):
    pass

def add_failure(outcome, reason):
    """The outcome with reason added: a completed outcome becomes aborted, an aborted one gains a clause."""
    if outcome == OUTCOME_COMPLETED:
        return OUTCOME_ABORTED + reason
    return outcome + "; " + reason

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
    sink      = None
    group     = None
    runner    = None
    line      = None
    failure   = None
    facts     = {}
    try:
        vehicle = load_json(VEHICLE_FILE)
        flight_plan = load_json(FLIGHT_PLAN_FILE)
        check_throttle_range(vehicle)
        record_to_sd = check_telemetry_sink(vehicle) == SINK_SD
        core = ControlCore(vehicle, flight_plan)
        read_startup(vehicle)  # refuse a bad startup or fuses section before anything is armed
        fuse_settings = read_fuses(vehicle)
        session_name = read_session_name() if record_to_sd else None

        line = start_line.make()
        sink = make_sd_sink(vehicle) if record_to_sd else BlackholeSink()
        telemetry = init_session(vehicle, sink, session_name)
        if record_to_sd:
            print("Session: " + sink.path)
        else:
            print("Telemetry is not recorded: telemetry.sink is none.")

        imu = make_imu(vehicle)

        group, runner = motors.start_motors()
        line.value(1)
        facts["line_high_ticks_ms"] = utime.ticks_ms()
        arm_ms = motors.arm_group(group, runner)
        facts["arm_ms"] = arm_ms
        print("Armed after {}ms.".format(arm_ms))

        start_up_motors(group, runner, vehicle)
        duration_s = flight_plan["duration_s"]

        stabilize(core,
                  group,
                  runner,
                  telemetry,
                  imu,
                  fuse_settings,
                  duration_ms=s_to_ms(duration_s) if duration_s is not None else None)

    except BaseException as e:  # KeyboardInterrupt (mpremote Ctrl-C) included: the motors must still stop
        # Nothing slow here: the console and the SD card wait until the motors are stopped in finally
        outcome = OUTCOME_ABORTED + abort_reason(e)
        failure = e

    finally:
        # Each cleanup step is guarded on its own: one that fails must not skip the
        # ones after it, and the summary line is always printed
        if group is not None:
            try:
                exited = motors.stop_motors(group, runner)
                facts["schedule_behind_count"] = runner.schedule_behind_count
                if not exited:
                    outcome = add_failure(outcome, "Core 1 loop did not stop before deactivate()")
            except Exception as e:
                outcome = add_failure(outcome, "stopping the motors failed: " + abort_reason(e))
        if line is not None:
            try:
                line.value(0)
            except Exception as e:
                outcome = add_failure(outcome, "start line reset failed: " + abort_reason(e))
        if failure is not None:
            try:
                sys.print_exception(failure)
                if telemetry is not None:
                    telemetry.write_crash_log(failure)  # swallows its own errors: the card may be what failed
            except Exception as e:
                outcome = add_failure(outcome, "reporting the abort failed: " + abort_reason(e))
        if sink is not None and sink.path is not None:
            try:
                sink.write_meta(outcome, facts)
            except Exception as e:
                outcome = add_failure(outcome, "meta.txt write failed: " + abort_reason(e))
        try:
            if telemetry is not None:
                telemetry.end_session()
            elif sink is not None:
                sink.close()
        except Exception as e:
            outcome = add_failure(outcome, "closing the SD session failed: " + abort_reason(e))
        print_summary(outcome, facts)

    if outcome != OUTCOME_COMPLETED:
        raise FlightAborted(outcome)

if __name__ == '__main__':
    try:
        run()
    except FlightAborted:
        sys.exit(1)  # the summary above already carries the reason

"""
Preflight sweep -- open loop, before every flight: each motor in turn pushes its lever end down to the end stop.

Order M2, M1, M4, M3: four end-to-end moves, the last leaving the M1 end down, the start position of a flight. While
the lever moves, the IMU is sampled exactly as the flight reads it; the wingman records the encoder from the start
line (GPIO 15). The PC then checks (preflight_check.py) that each motor pushed its own end down and that the IMU
follows the encoder, before any closed-loop flight. This replaces an in-flight sign fuse: the flight controller
has no encoder.

Run via:  python pipelines/flight-runner/scripts/pico_run.py pipelines/flight-runner/scripts/preflight_sweep.py
(run.py runs it as its preflight stage, with the encoder recorder started first). Needs deploy.py --full.

No I/O while the motors run: samples go into preallocated arrays and are printed after the motors have stopped.
Output: one PREFLIGHT line of facts, one PHASE line per push, one S line per sample, then "Done".

The throttle values were set for the previous motors and ESCs and have not been re-measured on the 4-in-1 AM32
power train; treat them as provisional.
"""
from micropython import const
import array
import utime

import flight
import motors
import start_line

THROTTLE_SPINUP = const(100)
THROTTLE_PUSH = const(350)
SPINUP_MS = const(1000)
PUSH_MS = const(3000)

# Motor indices in MotorGroup order (0 = M1 ... 3 = M4). M1 and M3 push the M1 end down, M2 and M4 the other end.
SWEEP_ORDER = (1, 0, 3, 2)

MAX_SAMPLES = const(2400)   # four phases of SPINUP_MS + PUSH_MS at the GRV rate of 100 Hz need 1600
IMU_POLL_US = const(500)


class Samples:
    """Preallocated IMU samples: no allocation while the motors run."""

    def __init__(self, capacity):
        self.t_ms = array.array("i", [0] * capacity)
        self.phase = array.array("b", [0] * capacity)
        self.qr = array.array("f", [0.0] * capacity)
        self.qi = array.array("f", [0.0] * capacity)
        self.gx = array.array("f", [0.0] * capacity)
        self.count = 0
        self.overflow = 0

    def add(self, t_ms, phase, qr, qi, gx):
        if self.count >= len(self.t_ms):
            self.overflow += 1
            return
        i = self.count
        self.t_ms[i] = t_ms
        self.phase[i] = phase
        self.qr[i] = qr
        self.qi[i] = qi
        self.gx[i] = gx
        self.count += 1


def sample_for(runner, imu, samples, phase, duration_ms, last_grv_ts):
    """Record one sample per new GRV report for duration_ms. Returns the last GRV sensor timestamp seen."""
    start = utime.ticks_ms()
    while utime.ticks_diff(utime.ticks_ms(), start) < duration_ms:
        motors.check_runner(runner)
        if imu.update_sensors() == 0:
            utime.sleep_us(IMU_POLL_US)
            continue
        grv = imu.game_quaternion.get()
        if grv.sensor_ts_ms == last_grv_ts:
            continue
        last_grv_ts = grv.sensor_ts_ms
        qr, qi, _, _ = grv.data
        samples.add(utime.ticks_ms(), phase, qr, qi, imu.gyro.get().data[0])
    return last_grv_ts


def main():
    vehicle = flight.load_json(flight.VEHICLE_FILE)
    samples = Samples(MAX_SAMPLES)
    phases = []
    line = start_line.make()
    imu = flight.make_imu(vehicle)
    group = None
    runner = None
    try:
        group, runner = motors.start_motors()
        line.value(1)
        line_high_ticks_ms = utime.ticks_ms()
        arm_ms = motors.arm_group(group, runner)
        imu.update_sensors()  # flush what arrived while arming
        last_grv_ts = 0.0
        for phase, motor in enumerate(SWEEP_ORDER):
            throttles = [0] * group.motor_count
            throttles[motor] = THROTTLE_SPINUP
            group.set_all_throttles(throttles)
            start_ms = utime.ticks_ms()
            last_grv_ts = sample_for(runner, imu, samples, phase, SPINUP_MS, last_grv_ts)
            throttles[motor] = THROTTLE_PUSH
            group.set_all_throttles(throttles)
            last_grv_ts = sample_for(runner, imu, samples, phase, PUSH_MS, last_grv_ts)
            phases.append((phase, motor, start_ms, utime.ticks_ms()))
        group.set_all_throttles([0] * group.motor_count)
    finally:
        if group is not None and not motors.stop_motors(group, runner):
            raise RuntimeError("Core 1 loop did not stop before deactivate()")
        line.value(0)

    print("PREFLIGHT line_high_ticks_ms={} arm_ms={} samples={} overflow={}".format(
        line_high_ticks_ms, arm_ms, samples.count, samples.overflow))
    for phase, motor, start_ms, end_ms in phases:
        print("PHASE {} motor={} start_ms={} end_ms={}".format(phase, motor + 1, start_ms, end_ms))
    for i in range(samples.count):
        print("S {} {} {:.6f} {:.6f} {:.6f}".format(
            samples.t_ms[i], samples.phase[i], samples.qr[i], samples.qi[i], samples.gx[i]))
    print("Done -- sweep complete, M1 end at restrictor.")


main()

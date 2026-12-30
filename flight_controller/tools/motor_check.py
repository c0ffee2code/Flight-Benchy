"""
Motor check -- arms all four motors, then spins each one alone and reports its eRPM.

Confirms that every ESC answers with a real eRPM after wiring changes.
Run via:  python flight_controller/tools/pico_run.py flight_controller/tools/motor_check.py
Needs the motor driver deployed (deploy.py --full). Prints facts only.
"""
from micropython import const
import utime

import motors

CHECK_THROTTLE = const(100)
SPIN_MS        = const(2000)
PAUSE_MS       = const(1000)
SAMPLE_MS      = const(20)   # decode pace: decoding is too slow for the command loop, so it runs here


def spin_one(group, runner, index):
    """Spin motor `index` alone; return (real_erpm_values, decoded_count)."""
    throttles = [0] * group.motor_count
    throttles[index] = CHECK_THROTTLE
    group.set_all_throttles(throttles)
    erpms = []
    decoded = 0
    last = None
    start = utime.ticks_ms()
    while utime.ticks_diff(utime.ticks_ms(), start) < SPIN_MS:
        motors.check_runner(runner)
        capture = group.raw_telemetry(index)
        if capture is not None and capture != last:
            last = capture
            decoded += 1
            erpm = motors.real_erpm(group, index, capture)
            if erpm is not None:
                erpms.append(erpm)
        utime.sleep_ms(SAMPLE_MS)
    group.set_all_throttles([0] * group.motor_count)
    return erpms, decoded


def median(values):
    ordered = sorted(values)
    return ordered[len(ordered) // 2] if ordered else 0


def main():
    group, runner = motors.start_motors()
    try:
        arm_ms = motors.arm_group(group, runner)
        print("Armed after {}ms.".format(arm_ms))
        for index, (sm, pin) in enumerate(motors.MOTOR_LAYOUT):
            print("M{} (GPIO {}) spinning at {} ...".format(index + 1, pin, CHECK_THROTTLE))
            erpms, decoded = spin_one(group, runner, index)
            print("M{} (GPIO {}): real_erpm_replies={}/{} median_erpm={}".format(
                index + 1, pin, len(erpms), decoded, median(erpms)))
            motors.wait_ms(runner, PAUSE_MS)
    finally:
        if not motors.stop_motors(group, runner):
            raise RuntimeError("Core 1 loop did not stop before deactivate()")
    motors.check_runner(runner)  # the loop may have died after the last check, before the zeros went out
    print("Done -- motor check complete.")


main()

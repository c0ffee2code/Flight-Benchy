"""
Motor check -- arms all four motors, then spins each one alone and reports its eRPM.

Confirms the GPIO -> ESC channel -> mount mapping after wiring changes. The
mixer drives M1 and M3 together (one lever end) and M2 and M4 together (the
other end): watch which end each motor pushes down and compare with that.
Run via:  python pipelines/flight-runner/scripts/pico_run.py pipelines/flight-runner/scripts/motor_check.py
Needs the motor driver deployed (deploy.py --full). Prints facts only; the
operator judges the mapping.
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
            reply = group.decode_telemetry(index, capture)
            decoded += 1
            if reply["crc_ok"] and not reply["not_running"]:
                erpms.append(reply["erpm"])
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
    print("Done -- motor check complete.")


main()

"""Guided three-axis IMU check: calls out each move, then reports which angle it changed.

Never arms the motors, never touches the SD card. Run it from your own terminal, so the prompts appear live
(the files must be deployed first):
  python pipelines/flight-runner/scripts/pico_run.py flight_controller/src/imu_axes_check.py

Angles come from the game rotation vector, raw: no configuration sign and no lever formula applied. Each move is
measured against the level reading taken just before it, so yaw drift does not accumulate between moves.
"""
import math
import sys
import utime

from imu import bring_up_imu
from core.attitude import quaternion_to_euler_deg

GRV_HZ       = 100
GYRO_HZ      = 100
SETTLE_S     = 5       # the IMU's fusion needs a few seconds to settle after start
GET_READY_S  = 3       # countdown before each move
HOLD_S       = 5       # time to make the move and hold it
RETURN_S     = 4       # time to get back to level
IMU_POLL_US  = 500     # yield when update_sensors() returns 0 (no new IMU data)
MS_PER_S     = 1000
MIN_MOVE_DEG = 10.0    # a smaller change counts as "did not move"
FULL_TURN    = 360.0

MOVES = (
    ("NOSE DOWN", "tip the NOSE DOWN about 30 deg and HOLD it"),
    ("RIGHT SIDE DOWN", "tip the RIGHT SIDE DOWN about 30 deg and HOLD it"),
    ("TURN CLOCKWISE", "turn it CLOCKWISE (seen from above) about 90 deg and HOLD it"),
)
AXES = ("roll", "pitch", "yaw")


def wrap_deg(angle):
    return (angle + FULL_TURN / 2) % FULL_TURN - FULL_TURN / 2


def read_for(imu, seconds):
    """Keep the IMU drained for `seconds`; print the angles once a second and return the last (roll, pitch, yaw)."""
    angles = None
    start_ms = utime.ticks_ms()
    next_print_ms = MS_PER_S
    while True:
        elapsed_ms = utime.ticks_diff(utime.ticks_ms(), start_ms)
        if elapsed_ms >= seconds * MS_PER_S:
            break
        if imu.update_sensors() == 0:
            utime.sleep_us(IMU_POLL_US)
            continue
        grv = imu.game_quaternion.get()
        if len(grv.data) == 0:
            continue
        angles = quaternion_to_euler_deg(*grv.data)
        if elapsed_ms >= next_print_ms:
            next_print_ms += MS_PER_S
            print("      roll {:7.1f}  pitch {:7.1f}  yaw {:7.1f}".format(*angles))
    if angles is None:
        raise RuntimeError("no rotation vector from the IMU")
    return angles


def describe(change):
    """The axis that changed most and its sign, as text."""
    index = max(range(len(AXES)), key=lambda i: abs(change[i]))
    if abs(change[index]) < MIN_MOVE_DEG:
        return "no clear movement"
    return "{} goes {}".format(AXES[index], "POSITIVE" if change[index] > 0 else "NEGATIVE")


def run():
    print("=== IMU axes check ===")
    print("The NOSE (front) is the end where the USB cable plugs into the Pico.")
    print("Put the frame down level and keep it still.")
    imu = bring_up_imu(GRV_HZ, GYRO_HZ)
    print("Settling for {} s...".format(SETTLE_S))
    read_for(imu, SETTLE_S)

    results = []
    for number, (name, instruction) in enumerate(MOVES):
        print("")
        print("Move {} of {}. Stay LEVEL and wait for NOW...".format(number + 1, len(MOVES)))
        level = read_for(imu, GET_READY_S)
        print(">>> NOW: {}".format(instruction))
        held = read_for(imu, HOLD_S)
        change = tuple(wrap_deg(held[i] - level[i]) for i in range(len(AXES)))
        results.append((name, change))
        print("<<< Got it. Return to LEVEL.")
        read_for(imu, RETURN_S)

    print("")
    print("=== Result (change from level, deg) ===")
    for name, change in results:
        print("{:16s} roll {:7.1f}  pitch {:7.1f}  yaw {:7.1f}  -> {}".format(
            name, change[0], change[1], change[2], describe(change)))


try:
    run()
except KeyboardInterrupt:
    print("Interrupted.")
except Exception as e:
    sys.print_exception(e)
print("Done.")

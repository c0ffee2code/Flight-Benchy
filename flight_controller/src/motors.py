"""Four bidirectional DShot motors on a 4-in-1 AM32 ESC: build, arm, stop.

The DShot library leaves the command loop to the application. Here it runs on
Core 1 (core1_runner.py), so the control loop on Core 0 never
starves the ESCs of frames. Stopping the motors is the application's job:
stop_motors() sends throttle 0 through the running loop, stops the loop, then
ends the signal.
"""
from micropython import const
from machine import Pin
import gc
import utime

from dshot_pio import BidirectionalDShot, DSHOT_SPEEDS
from motor_group import MotorGroup
from core1_runner import Core1Runner

# Motor signal pins: ESC channels 1-4, one contiguous block
PIN_MOTOR1 = const(6)
PIN_MOTOR2 = const(7)
PIN_MOTOR3 = const(8)
PIN_MOTOR4 = const(9)

DSHOT_SPEED = DSHOT_SPEEDS.DSHOT600

# (TX state machine, pin) per motor, in motor-index order. Each bidirectional
# motor takes its TX state machine and the one above it for the reply receiver;
# a pair fills most of a PIO block's instruction memory, so two pairs share
# PIO0 (state machines 0-3) and two share PIO1 (4-7).
MOTOR_LAYOUT = (
    (0, PIN_MOTOR1),
    (2, PIN_MOTOR2),
    (4, PIN_MOTOR3),
    (6, PIN_MOTOR4),
)

# Arming waits for the library's window plus every ESC replying steadily. An ESC
# that reboots while arming adds a few seconds per reboot; past this margin the
# arm is treated as failed.
ARM_TIMEOUT_MARGIN_MS = const(16000)
ARM_POLL_MS = const(1)

# How often wait_ms() checks the Core 1 loop for an error
RUNNER_CHECK_MS = const(10)

# How long stop_motors() lets the loop send throttle 0 before stopping it: about 19 frames, and an ESC acts on the
# first valid one
STOP_SETTLE_MS = const(20)


class ArmingError(Exception):
    pass


def build_motor_group(layout=MOTOR_LAYOUT):
    """MotorGroup of bidirectional motors, one per (tx_state_machine, pin) entry."""
    return MotorGroup([
        BidirectionalDShot(sm, Pin(pin), DSHOT_SPEED, rx_state_machine_id=sm + 1)
        for sm, pin in layout
    ])


def start_motors(layout=MOTOR_LAYOUT):
    """Build the group and start its command loop on Core 1. Returns (group, runner)."""
    group = build_motor_group(layout)
    runner = Core1Runner(group.update, group.UPDATE_INTERVAL_US)
    runner.start()
    return group, runner


def check_runner(runner):
    """Re-raise an error the Core 1 loop died with."""
    if runner.error is not None:
        raise runner.error


def arm_group(group, runner):
    """Arm all motors and wait until ARMED. Returns the time it took, in ms.

    Raises ArmingError with the per-motor reply status when arming does not
    complete in time, and the Core 1 error when the command loop died.
    """
    gc.collect()  # start the window with a clean heap: fewer collections pausing Core 1 while arming
    start = utime.ticks_ms()
    group.arm()
    timeout_ms = group.DEFAULT_ARM_DURATION_MS + ARM_TIMEOUT_MARGIN_MS
    while not group.is_armed():
        check_runner(runner)
        if utime.ticks_diff(utime.ticks_ms(), start) > timeout_ms:
            raise ArmingError(
                "arming did not complete within {}ms; per motor (replying_for_ms, last_reply_ms_ago), "
                "None = no reply: {}".format(timeout_ms, group.arming_status()))
        utime.sleep_ms(ARM_POLL_MS)
    return utime.ticks_diff(utime.ticks_ms(), start)


def wait_ms(runner, duration_ms):
    """Sleep duration_ms while watching the Core 1 loop for an error."""
    start = utime.ticks_ms()
    while utime.ticks_diff(utime.ticks_ms(), start) < duration_ms:
        check_runner(runner)
        utime.sleep_ms(RUNNER_CHECK_MS)


def real_erpm(group, index, capture):
    """eRPM of one capture when it is a real reply, else None.

    A real reply is CRC-valid and not AM32's "not running". A capture is not
    proof that the ESC replied: a silent ESC lets the receiver capture the
    driver's own frame, which can pass the CRC. Too slow for the control loop.
    """
    reply = group.decode_telemetry(index, capture)
    if reply["crc_ok"] and not reply["not_running"]:
        return reply["erpm"]
    return None


def stop_motors(group, runner):
    """Throttle 0, stop the loop, end the signal. Returns False when the loop did not exit.

    The order matters. Ending the signal alone leaves an AM32 motor at its last throttle until the ESC's signal-loss
    timeout, throttle 0 only goes out while the loop runs, and the loop has to be out of the state machines before
    deactivate() touches them. When the loop has already died nothing can send the zeros, and the ESC's timeout stops
    the motors. The signal is ended even when the loop did not exit: cutting it comes first.
    """
    if runner.running and runner.error is None:
        group.set_all_throttles([0] * group.motor_count)
        utime.sleep_ms(STOP_SETTLE_MS)
    exited = runner.stop()
    group.deactivate()
    return exited

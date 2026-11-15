"""
Open-loop position reset -- drives the M1 end to the restrictor (resting position).

Arms M1 alone, applies a fixed M1 throttle for RESET_DURATION_MS, then stops it.
Run via:  python pipelines/flight-runner/scripts/pico_run.py pipelines/flight-runner/scripts/reset_position.py
Needs the motor driver deployed (deploy.py --full). No SD card or encoder access -- open-loop only.

The throttle values were set for the previous motors and ESCs and have not been
re-measured on the 4-in-1 AM32 power train; treat them as provisional.
"""
from micropython import const

import motors

THROTTLE_MIN      = const(100)
THROTTLE_RESET    = const(350)
IDLE_MS           = const(1500)
RESET_DURATION_MS = const(3000)
COOLDOWN_MS       = const(500)

M1_ONLY = (motors.MOTOR_LAYOUT[0],)


def main():
    group, runner = motors.start_motors(M1_ONLY)
    try:
        arm_ms = motors.arm_group(group, runner)
        print("Armed after {}ms.".format(arm_ms))
        group.set_all_throttles([THROTTLE_MIN])
        motors.wait_ms(runner, IDLE_MS)
        print("Applying M1 reset thrust ({} for {}ms) ...".format(THROTTLE_RESET, RESET_DURATION_MS))
        group.set_all_throttles([THROTTLE_RESET])
        motors.wait_ms(runner, RESET_DURATION_MS)
        group.set_all_throttles([THROTTLE_MIN])
        motors.wait_ms(runner, COOLDOWN_MS)
    finally:
        if not motors.stop_motors(group, runner):
            raise RuntimeError("Core 1 loop did not stop before deactivate()")
    print("Done -- M1 end at restrictor.")


main()

"""The start line: an output that is high from just before arming until the motors are stopped.

It times a consumer's own recording against the flight (SPEC.md, "Public surface"). With nothing connected it drives
an unused pin and changes nothing.
"""

START_PIN = 15  # read on the PC too, which cannot import machine: that import is inside make()


def make():
    """The start line as an output, low."""
    from machine import Pin
    return Pin(START_PIN, Pin.OUT, value=0)

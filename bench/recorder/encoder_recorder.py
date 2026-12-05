"""Bench encoder recorder: runs on the wingman (the bench's second Pico 2), never on the flight Pico.

The AS5600 at the lever's pivot is bench ground truth, not part of the vehicle. This program samples it at a
fixed period while the start line is high and streams every sample to the PC over USB. The flight Pico drives
the start line (GPIO 15) high from just before arming until its motors are stopped, so the line's rising edge
is the time origin both boards share: the flight Pico reports the ticks_ms at which it raised the line, and
the PC places every sample on the flight's time axis from there.

Everything about the wiring comes from the caller's arguments; nothing about the flight Pico is written here.

Gate: the line must first be seen low for GATE_LOW_MS. A flight Pico that has just been reset leaves the line
undriven, and it drifts high; without the gate the time origin would land before the run.

Stream, one text line each:
  START sda=<pin> scl=<pin> sync_pin=<pin> period_us=<us>
  E <index> <t_us since the line went high> <raw angle 0..4095>
  END samples=<n> missed=<n> reason=<ended|timeout: ...|error: ...>
The index counts every sample, so a lost line is visible on the PC. A deadline the loop could not keep is
skipped, never made up with a burst, and counted as missed. Raw counts only: the PC turns them into degrees.
"""
from micropython import const
from machine import I2C, Pin
import sys
import utime

from as5600 import AS5600

I2C_BUS = const(0)
I2C_FREQ_HZ = const(400_000)
GATE_LOW_MS = const(2)       # the start line must have been low this long before the gate opens
TAIL_MS = const(30)          # the line low this long after high ends the recording
GATE_POLL_US = const(300)


def write_line(text):
    sys.stdout.write(text + "\n")


def wait_for_gate(sync, wait_ms):
    """Wait for the start line to be low for GATE_LOW_MS, then high. Returns None, or the reason for giving up."""
    began = utime.ticks_ms()
    low_since = None
    seen_low = False
    while True:
        if utime.ticks_diff(utime.ticks_ms(), began) > wait_ms:
            if seen_low:
                return "timeout: the start line never went high"
            return "timeout: the start line never went low"
        if sync.value():
            if seen_low:
                return None
            low_since = None
        elif low_since is None:
            low_since = utime.ticks_ms()
        elif utime.ticks_diff(utime.ticks_ms(), low_since) >= GATE_LOW_MS:
            seen_low = True
        utime.sleep_us(GATE_POLL_US)


def record(encoder, sync, period_us, max_record_ms):
    """Sample until the line has been low for TAIL_MS. Returns (samples, missed, reason)."""
    t0 = utime.ticks_us()
    next_due = t0
    index = 0
    missed = 0
    low_since = None
    while True:
        remaining = utime.ticks_diff(next_due, utime.ticks_us())
        if remaining > 0:
            utime.sleep_us(remaining)
        t_us = utime.ticks_diff(utime.ticks_us(), t0)
        raw = encoder.read_raw_angle()
        write_line("E {} {} {}".format(index, t_us, raw))
        index += 1

        next_due = utime.ticks_add(next_due, period_us)
        while utime.ticks_diff(next_due, utime.ticks_us()) <= 0:
            next_due = utime.ticks_add(next_due, period_us)
            missed += 1

        if sync.value():
            low_since = None
        elif low_since is None:
            low_since = utime.ticks_ms()
        elif utime.ticks_diff(utime.ticks_ms(), low_since) >= TAIL_MS:
            return index, missed, "ended"
        if t_us // 1000 > max_record_ms:
            return index, missed, "timeout: the start line stayed high"


def run(sda, scl, sync_pin, period_us, wait_ms, max_record_ms):
    """Record one run: wait up to wait_ms for the start line, then sample for at most max_record_ms."""
    samples = 0
    missed = 0
    try:
        i2c = I2C(I2C_BUS, sda=Pin(sda), scl=Pin(scl), freq=I2C_FREQ_HZ)
        encoder = AS5600(i2c)
        sync = Pin(sync_pin, Pin.IN)
        write_line("START sda={} scl={} sync_pin={} period_us={}".format(sda, scl, sync_pin, period_us))
        reason = wait_for_gate(sync, wait_ms)
        if reason is None:
            samples, missed, reason = record(encoder, sync, period_us, max_record_ms)
    except Exception as e:
        reason = "error: {}: {}".format(type(e).__name__, e)
    write_line("END samples={} missed={} reason={}".format(samples, missed, reason))

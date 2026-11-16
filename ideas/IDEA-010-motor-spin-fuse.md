# IDEA-010: Motor spin fuse -- abort when a commanded motor reports no real eRPM

## Background

With bidirectional DShot (DR-017), every ESC reports its motor's eRPM. A motor told to spin
that reports "not running", or nothing usable, is a failed motor, and a lever with a
dead motor at one end is not under control. The DShot bench aborts a run on exactly that:
its `SpinWatch` (`dependencies/DShot/tests/bench/decode_tally.py`) trips when a motor
commanded at throttle 48 or more decodes no real eRPM for 2 s. A real eRPM is a CRC-valid
reply other than AM32's "not running". The classification lives in `motors.real_erpm()`.

A first version ran inside the control loop. Each check decoded one motor's newest capture
in turn, on every outer tick (100 Hz), and also during the idle settle and the prespin
ramp. It was removed before any flight: a pure-Python GCR + CRC decode on every outer
tick adds time to the control cycle, on the path the derivative terms see. The DShot
driver itself documents decoding as too slow for the command loop.

## What a reintroduction has to settle

- **Decode budget.** Measure one `decode_telemetry()` on the Pico 2 before choosing a cadence.
  A 2 s trip limit needs far fewer decodes than 100 per second: one decode per motor every
  200-500 ms still gives several samples per limit window.
- **Where the decode runs.** Options:
  - rate-limited by elapsed ms on Core 0;
  - on a cycle that does no SD write;
  - outside the control loop entirely, e.g. folded into the telemetry decimation.
  Core 1 is out: it runs the paced command loop, and the DShot bench keeps decode off it.
- **What it can and cannot catch.** A capture is not proof that the ESC replied: a silent ESC
  lets the receiver capture the driver's own frame, which can pass the CRC. The fuse catches
  a motor that reports "not running" or garbage, not every silent ESC. A check of eRPM
  against the commanded throttle would close part of that gap, but needs the thrust/RPM
  data DR-007 is meant to produce.
- **Coverage before closed-loop control.** The motors run at `throttle_min` during the 5 s settle
  and through the prespin ramp. A dead motor there is cheaper to catch than mid-flight.

## Evidence to collect first

The eRPM columns in `log.csv` (`ERPM_M1..ERPM_M4`) show, per flight, how often a
commanded motor goes without a real reply and for how long. That data comes from the
first flights after retuning, and decides the limit and cadence without guessing.

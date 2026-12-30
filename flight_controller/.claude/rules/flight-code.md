---
paths:
  - "src/**/*.py"
  - "tests/**/*.py"
  - "pc/**/*.py"
  - "tools/**/*.py"
---

# Rules the flight code must keep

How the code works is in `SPEC.md`. These are the rules to keep, with a pointer to the record in `decision/` that says
why where one exists.

1. **Every code path that arms the motors stops them in `finally`, with one call: `motors.stop_motors()`.** It sends
   throttle 0 through the still-running Core 1 loop, stops the loop, then ends the signal. Ending the signal alone does
   not stop an AM32 motor: it holds its last throttle until the ESC's signal-loss timeout. Do not chain other stop
   calls around it. When it reports that the loop did not exit, the run is an abort, never silently ignored. A fuse
   stops the motors by raising; `finally` does the rest. (DR-017)
2. **Throttle is 0 or 48-1000.** The driver raises on anything else; it does not clamp. A configuration is validated by
   the consumer before it reaches the Pico, and `flight.py` repeats the check before arming. (DR-017)
3. **The control loop has a budget.** No reply decoding, no `print()`, no string formatting and no per-cycle allocation
   inside it. Raw DShot captures are logged and decoded on the PC. Console and SD activity on Core 0 spreads the frame
   spacing of Core 1's command loop. (DR-016, DR-017)
4. **The vehicle's configuration files are the single source of truth** for every algorithm parameter (`vehicle.json`
   and `flight_plan.json`, see `SPEC.md`). Each is copied raw into the run folder, never re-serialised. Validation of
   keys is all or none: do not add a guard for one key while its siblings use raw access.
5. **Signs come from configuration, never from hardcoded negations.** The IMU's mounting is
   `vehicle.sensor_orientation.body_from_imu`; which motors turn the body about each axis is the mix table,
   `vehicle.mixer.motors`. All angles and rates are in the body's axes (x forward, y right, z down). Raw IMU values
   become angle and rate only through `ControlCore.attitude()` / `body_rates()` (and the same remap inside `step()`),
   which a consumer's checks use too.
6. **`core/` stays hardware-free** (no `machine`, `utime`, `micropython` imports), so it is unit-tested on the PC.
7. **The vehicle is not the bench.** Nothing here reads the encoder or any bench configuration, and nothing is imported
   from outside this repository. Its one bench hook is the start line output, which times the consumer's encoder
   recording.
8. **The Pico reports facts; it never judges a run.** `flight.py` prints one `Outcome:` line, and writes `meta.txt` when `telemetry.sink` is `sd`;
   pass or fail is decided by the consumer. (DR-017)
9. **`src/` holds everything that flies on the drone; `tests/` holds every test of it** (plain pytest, PC only, `src/`
   on the path, a configuration of the tests' own). A test that needs a bench, a wingman or a PC pipeline belongs to the
   consumer.
10. **The telemetry record format is defined once, in `core/record_format.py`**, which the recorder and the PC decoder
    (`pc/`) import. A change to it changes the recorder's packing call and the round-trip test in the same change. (DR-016)

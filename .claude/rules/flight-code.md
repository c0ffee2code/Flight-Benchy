---
paths:
  - "src/**"
---

# Rules the flight code must keep

How the code works is in the README ("Architecture") and the decision records. These are the rules to keep, with a
pointer to the record that says why where one exists.

1. **Every script that arms the motors stops them in `finally`, with one call: `motors.stop_motors()`.** It sends
   throttle 0 through the still-running Core 1 loop, stops the loop, then ends the signal. Ending the signal alone does
   not stop an AM32 motor: it holds its last throttle until the ESC's signal-loss timeout. Do not chain other stop
   calls around it. When it reports that the loop did not exit, the run is an abort, never silently ignored. A fuse
   stops the motors by raising; `finally` does the rest. (DR-017)
2. **Throttle is 0 or 48-500.** The driver raises on anything else; it does not clamp. A config is validated on the PC
   before it reaches the Pico, and `flight.py` repeats the check before arming. (DR-017)
3. **The control loop has a budget.** No reply decoding, no `print()`, no string formatting and no per-cycle allocation
   inside it. Raw DShot captures are logged and decoded on the PC. Console and SD activity on Core 0 spreads the frame
   spacing of Core 1's command loop. (DR-016, DR-017)
4. **`config.json` is the single source of truth.** Every algorithm and bench parameter comes from it, and it is copied
   raw into each run folder, never re-serialised. Validation of config keys is all or none: do not add a guard for one key
   while its siblings use raw access.
5. **Signs come from config, never from hardcoded negations.** Sensor orientation is `bench.sensor_orientation`.
   `imu_invert` covers both roll and the gyro, which measure the same physical axis. Control signs are `vehicle.signs`.
   All angles are in encoder convention: positive = M1 end lower (README, "Sign convention"; the setpoint: DR-014).
6. **`core/` stays hardware-free** (no `machine`, `utime`, `micropython` imports), so it is unit-tested on the PC.
7. **The Pico reports facts; it never judges a run.** `flight.py` prints one `Outcome:` line and writes `meta.txt`;
   pass or fail is decided on the PC. (DR-017)
8. **A change to the telemetry record format** is mirrored in `pull_flights.py` in the same change; a test checks that
   the two agree. (DR-016)

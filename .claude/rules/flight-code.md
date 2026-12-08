---
paths:
  - "flight_controller/**"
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
4. **Each configuration file is the source of truth for its own keys.** `vehicle.json` and `flight_plan.json` hold every
   algorithm parameter and are copied raw into each run folder; `bench.json` holds the bench's. None is ever
   re-serialised. Validation of config keys is all or none: do not add a guard for one key
   while its siblings use raw access.
5. **Signs come from config, never from hardcoded negations.** IMU orientation is `vehicle.sensor_orientation`:
   `imu_invert` covers both roll and the gyro, which measure the same physical axis. Control signs are `vehicle.signs`.
   All angles are in encoder convention: positive = M1 end lower (README, "Sign convention"; the setpoint: DR-014).
   Raw IMU values become angle and rate only through `ControlCore.imu_roll()` / `gyro_rate()`, which the PC's preflight
   check uses too.
6. **`core/` stays hardware-free** (no `machine`, `utime`, `micropython` imports), so it is unit-tested on the PC.
7. **The flight controller is the vehicle, not the bench.** Nothing in `flight_controller/src/` reads the encoder or the
   bench configuration; it reads `vehicle.json` and `flight_plan.json` only. Its one bench hook is the start line output, which
   times the wingman's encoder recording. (DR-018)
8. **The Pico reports facts; it never judges a run.** `flight.py` prints one `Outcome:` line, and writes `meta.txt` when `telemetry.sink` is `sd`;
   pass or fail is decided on the PC. (DR-017)
9. **`flight_controller/src/` holds everything that flies on the drone; `flight_controller/tests/` holds every test
   of it** (plain pytest, PC only, `src/` on the path). A test that needs the bench, the wingman or the PC pipelines
   belongs in the project's `tests/`, not here.
10. **The telemetry record format is defined once, in `core/record_format.py`.** The recorder and the PC decoder
    (`flight_controller/pc/`) import it. A change to it changes the recorder's packing call, the round-trip test and
    `pull_flights.py`'s CSV columns in the same change; tests check both. (DR-016)

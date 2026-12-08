# Vehicle specification

The vehicle is the code that flies: a hardware-free control core, the flight program for a Raspberry Pi Pico 2 (RP2350,
MicroPython), and the tests of both. This file is the root specification of the vehicle. A consumer (today the test
bench) relies on the "Public surface" section and on nothing else.

Where this file says "not built", the code does not do it yet; the sections that describe the code were checked against
the source.

## 1. Purpose and north star

- **Target:** a three-axis X-quad flown from a Pico 2: attitude from the full quaternion, cascaded angle and rate loops
  per axis, an X-quad mixer, upward thrust (IDEA-012).
- **Supported meanwhile:** the single-axis lever, as a vehicle profile. It stays supported for regression and tuning:
  one axis free, motors pushing down, cascaded PID on the BNO085 game rotation vector and calibrated gyroscope.
- **Before free flight:** on-board arm and disarm, failsafes (loss of link, tilt limit, spin fuse), a flight log and a
  control input that need no PC (IDEA-011). None of this is built.
- **Profile seam.** The mixer is the part that differs between profiles. Today only the lever mixer exists, and the
  control core builds it directly. The quad mixer is not built; a profile selection is a seam to be opened, not a
  feature.

## 2. Scope and non-goals

In scope: everything that runs on the flight Pico, the PC-side helpers that read what the vehicle writes
(`pc/`, section 6), the vehicle's tests, its configuration schemas, and the list of files to deploy (section 7).

Not in scope, and never imported or read by the vehicle:

- the AS5600 encoder and anything that reads it;
- the bench configuration (start angle, encoder settings) and the acceptance specification;
- PC pipeline code: running a flight, preflight, pulling, analysis;
- the quad mixer, failsafes, on-board arming (not built, see section 1).

The vehicle's one hook for a bench is the start line output (section 6).

## 3. Architecture

### Layout

- `src/core/` is hardware-free: no `machine`, `utime` or `micropython` imports. It holds the cascaded PID controller,
  the lever mixer, the control core and the telemetry record's definition (`record_format.py`), and is unit-tested on
  the PC.
- `src/flight.py` is the entry point, started from outside (today by the PC through `mpremote`). `src/motors.py` builds,
  arms and stops the motors. `src/telemetry/` holds the recorder and the SD card driver.
- `src/board.py` holds the IMU's I2C bus, pins and address; `src/imu.py` brings the IMU up; `src/core/attitude.py` turns a
  quaternion into roll, pitch and yaw; `src/imu_axes_check.py` is a readout of the raw three-axis IMU for checking the
  mounting (no motors, no SD card).
- `tests/` holds every test of the vehicle: plain pytest, PC only.
- `pc/` holds what a PC-side consumer imports (section 6): CPython only, never deployed. It is hardware-free, never
  imports `src/` modules that need hardware, and is the one place that puts `src/` on a consumer's path.

### Control core

`ControlCore` is a cascaded controller driven once per inner cycle with raw IMU values (quaternion components, the
gyroscope's x reading, the elapsed time, the measured report lag of the rotation vector). It is built as
`ControlCore(vehicle, flight_plan)` from the two parsed configuration files, each a plain dictionary; it never sees
a bench file or a merged dictionary.

- The outer angle loop runs every `rate frequency / angle frequency` inner cycles. It computes the angle error from the
  roll angle plus a feedforward lead (measured report lag plus a fixed actuator lag times the roll rate), minus the
  setpoint, and outputs a rate setpoint.
- The inner rate loop runs every cycle and tracks that rate on the calibrated gyroscope; its D term uses the measurement,
  not the error.
- The mixer turns the rate loop's output into four motor throttles around a base throttle: motors 3 and 4 follow
  motors 1 and 2.
- All signs come from configuration (section 5). The raw-to-controller conversions are `ControlCore.imu_roll` and
  `ControlCore.gyro_rate`.
- The constructor refuses a configuration whose base throttle plus or minus the rate loop's output limit leaves the
  throttle range.

### Flight loop

`flight.run()` does one flight:

1. load configuration, check the throttle range against the driver's limits and the telemetry sink, build the control
   core, and with sink `sd` read the session name the caller put on the Pico;
2. create the start line output; with sink `sd` mount the SD card, create the session folder and open the log, with
   sink `none` record nothing;
3. bring up the IMU: game rotation vector for the outer loop and calibrated gyroscope for the inner loop at the
   configured rates;
4. start the motors, raise the start line, record the tick at which it was raised, arm (waits until every ESC replies);
5. settle all motors at the minimum throttle, ramp to the base throttle, dwell;
6. run the control loop for the configured duration, or without limit when the duration is null;
7. in `finally`, whatever happened: stop the motors, lower the start line, write `meta.txt`, close the log, print the
   summary. Each cleanup step is guarded on its own.

The inner loop runs on IMU data delivery: when the IMU has no new packet the cycle is skipped after a short yield, and a
packet without a new gyroscope sample is skipped as well. Two fuses abort the run by raising: IMU staleness (no packet
for 100 ms) and control direction (the angle loop saturated while the error does not shrink, for 50 outer ticks). A
death of the motor command loop surfaces in the same way. Garbage collection is time-gated.

### Motors and the two cores

- Core 1 runs the DShot command loop (`Core1Runner` driving the motor group's `update`), so the control loop on Core 0
  never starves the ESCs of frames. Core 0 runs the flight loop, the IMU reads, the telemetry and the SD card.
- Four bidirectional DShot600 motors on GPIO 6-9, PIO state machines in pairs (0,1), (2,3) on PIO0 and (4,5), (6,7) on
  PIO1.
- `motors.stop_motors()` sends throttle 0 through the running Core 1 loop, stops the loop, then ends the signal. It
  returns false when the loop did not exit, which makes the run an abort.

### Telemetry

- `TelemetryRecorder` decimates by `sample_every` and packs one fixed-size binary record per kept cycle into a
  preallocated buffer. `SdSink` owns the SD lifecycle: mount, session folder, preallocated `log.tmp` written in whole
  sectors, then `log.bin` after a clean close; `crash.log` after a failure; `meta.txt` at the end.
- The record carries each motor's latest raw DShot reply, undecoded: decoding is too slow for the loop and happens on
  the PC.

## 4. Safety invariants

These hold for every change; they are the flight-code rules (`.claude/rules/flight-code.md`) in short form.

1. Every code path that arms the motors stops them in `finally` with one call, `motors.stop_motors()`. A fuse stops the
   motors by raising. Ending the signal alone does not stop an AM32 motor.
2. Throttle is 0 or 48-500. The driver raises on anything else and does not clamp. The configuration is checked before
   arming, and again by the consumer before it reaches the Pico.
3. The control loop has a budget: no reply decoding, `print()`, string formatting or per-cycle allocation inside it.
4. Every algorithm parameter comes from configuration; validation of configuration keys is all or none.
5. Signs come from configuration, never from hardcoded negations. All angles are in one convention (section 5).
6. `src/core/` stays hardware-free.
7. The vehicle reads no encoder and no bench configuration.
8. The Pico reports facts and never judges a run.

## 5. Configuration contract

The vehicle owns two configuration schemas and their validators. A consumer writes instances; it does not define keys.

- **`vehicle.json`** (the vehicle itself): `loops` (angle and rate: frequency, IMU report, PID gains, iterm limit, output
  limit), `motor` (base, minimum and maximum throttle), `feedforward` (actuator lag), `signs` (gyro, feedforward, error
  and mixer signs), `sensor_orientation` (IMU inversion, covering roll and gyro, which share one physical axis),
  `telemetry` (sink, sample decimation, preallocated log bytes).
- **`telemetry.sink`** is required: `sd` records on the SD card, `none` records nothing and leaves the card's pins alone.
  There is no default and no fallback: with `sd`, a card that does not mount aborts the run.
- **`flight_plan.json`** (the command the vehicle accepts): `setpoint` (roll, pitch and yaw; only roll is used today),
  and `duration_s` (null means no limit). The file has no profile field yet (see Open questions).

Rules:

- The vehicle reads these two files and no others. The bench's `bench.json` and the acceptance `specification.json` are
  not its business.
- `ControlCore` takes the two files as two arguments: `ControlCore(vehicle, flight_plan)`.
- The tests keep configuration files of their own under `tests/fixtures/` (`vehicle.json`, `flight_plan.json`); the test
  fixture reads only those, so nothing outside this folder is on the test path.
- At the start of a run the vehicle copies its own two files, byte for byte, into the run folder on the SD card. It
  never re-serialises them and never copies a file it does not own.
- Angle convention: every angle in configuration and telemetry has one sign convention, set by the frame; for the lever,
  positive means the first motor's end is lower. The convention is part of the profile's documentation, not of the code.
- Validation: the pure checking functions of the control module (motor range, driver range, telemetry sink) are the schema's executable
  part. A change to a schema is a change to them in the same commit.

## 6. Public surface

What a consumer may rely on. Each item has the rule for changing it.

| Item | Contract | Rule for change |
|------|----------|-----------------|
| Telemetry record | Little-endian binary: one unsigned 32-bit tick (ms), nineteen 32-bit floats, six unsigned 16-bit, four unsigned 32-bit. 108 bytes. Order: tick; quaternion r, i, j, k; GRV accuracy; GRV lag; gyro x; gyro accuracy; gyro lag; angle error; angle P, I, D; rate setpoint; rate error; rate P, I, D; PID output; throttles M1-M4; cycle time; maximum cycle time since the last record; four raw DShot captures. | Defined once, in `src/core/record_format.py`, which the recorder and the decoder both import. A change to the layout changes that module, the recorder's packing call and the round-trip test in the same commit, and raises the format version. |
| PC decoder | A consumer puts this folder on its path and imports `pc`. `decode_records` turns the bytes of `log.bin` into one tuple per whole record, in `FIELD_NAMES` order; a trailing partial record is ignored. `pc` also gives `FIELD_NAMES`, `RECORD_FMT` and `RECORD_SIZE`. Current state: the DShot captures are returned raw and the consumer converts them to eRPM, because that needs the DShot driver's reply decoder, which is not inside this folder yet (section 7). | Ships with the vehicle, versioned with the format. |
| Sign helpers | `ControlCore.imu_roll` and `ControlCore.gyro_rate`, exposed to the PC through `pc/`, so a consumer judges raw IMU values exactly as the controller sees them. | Signature and meaning stay; a change is a breaking version. |
| Configuration validators | The motor-range, driver-range and telemetry-sink checks (with the sink names `SINK_SD`, `SINK_NONE`), exposed through `pc/`. | Same version as the schemas. |
| Start line | GPIO 15 output: high from just before arming until the motors are stopped. The run records `line_high_ticks_ms`, the millisecond tick at which the line was raised. | The pin and the "high until stopped" meaning are fixed; a change is a breaking version. |
| Outcome | One console line `Outcome: completed` or `Outcome: aborted: <reason>`, followed by `key: value` fact lines, inside a summary block. A clean run exits normally; an abort exits non-zero. | New fact keys may be added; existing lines keep their meaning. |
| `meta.txt` | Only with `telemetry.sink` `sd`. In the run folder: `outcome=...` then one `key=value` line per fact (`line_high_ticks_ms`, `arm_ms`, `schedule_behind_count`). | Same as Outcome. |
| Run folder | Only with `telemetry.sink` `sd`: `<root>/<session name>/` on the SD card holding `vehicle.json`, `flight_plan.json`, `log.tmp` or `log.bin`, `meta.txt`, and `crash.log` after a failure. The session name is the consumer's, put on the Pico before the run. | New files may be added; these keep their names. |
| Configuration schemas | Section 5. | A key added with a default is a minor change; a key removed, renamed or reinterpreted is a breaking one. |

Versioning: the vehicle carries one version number. Breaking changes to any row raise the major number and are listed
in a changelog the consumer reads before it updates the submodule.

## 7. Dependencies

The vehicle's tests pass without any of these (section 8). Its deployment does not: the flight Pico is loaded with the
drivers from the repository's root `dependencies/` folder, which the vehicle shares with the bench. The drivers are git
submodules there, and no `deploy_manifest.json` exists. The list of files to upload is in the bench's deploy step
(`pipelines/flight-runner/scripts/deploy.py`): the vehicle's source from `src/`, and the drivers below from the root.

The drivers the flight program uses:

- BNO085 IMU driver (`bno08x`, `i2c`), from `dependencies/BNO085`.
- DShot driver (`dshot_pio`, `motor_group`, and the rest of the driver), from `dependencies/DShot/driver`, and the pieces
  of the DShot test bench that the flight program imports at run time (`core1_runner`, `start_line`), from
  `dependencies/DShot/tests/bench`.
- PCF8523 real-time clock driver, in `dependencies/PCF8523`: not uploaded by the deploy step today, and unused by a
  flight. It is meant for on-board session naming (IDEA-011).
- The SD card driver is part of `src/telemetry/`.
- The AS5600 driver (`dependencies/AS5600`) is not the vehicle's: it belongs to the bench.

Extraction still needs these: the drivers become submodules of the vehicle's repository; the deploy list moves into the
vehicle, as a manifest or as its own deploy step; and the bench's submodule entries for the drivers are removed once the
bench consumes the vehicle (section 9).

## 8. Self-containment rule

`cd flight_controller && python -m pytest` passes with nothing outside this folder on the path: no root configuration
file, no pipeline module, no sibling repository's source. A test that needs the bench, the wingman or the PC pipelines
belongs to the consumer.

## 9. Extraction notes

The folder is to become its own repository, with the bench consuming it as a submodule.

- Use `git filter-repo` on a scratch clone, keeping only this folder's paths. Name both the current paths and the paths
  the files had before the move into this folder (the flight code lived in `src/` and its tests in `tests/` at the
  project root before DR-018), so history from before the rename survives. The root `tests/` folder holds the pipelines'
  tests today, so the old `tests/` paths have to be named file by file, not as a folder. Do not use `git subtree split`: it follows one path name and loses the history of
  files that were renamed into it.
- After the filter, the folder's contents become the repository root; check that the self-containment rule holds there.
- Drivers move in as submodules of the new repository; the bench's submodule entries that pointed at them are removed
  once the bench consumes the vehicle.
- Run the tests in the extracted clone before the extraction is declared done.

## 10. Open questions

Not settled by the code as it stands:

- **Profile selection.** `flight_plan.json` has no profile field yet, and nothing selects a mixer by profile: the control
  core builds the lever mixer directly. The field's values and where the choice is made are open.
- **Imports from the DShot test bench.** The flight program imports `core1_runner` and `start_line`, which live in the
  DShot test bench submodule, not in the DShot driver. Whether they move into the vehicle's `src/` or stay a
  dependency is open.
- **Loop allocation.** Each cycle builds a list of four throttles for the motor group, which conflicts with the
  no-per-cycle-allocation rule; whether the driver can take them without a list is unchecked.
- **Hard-coded flight parameters.** The settle time, ramp step, ramp pause and dwell, the staleness limit and fuse trip
  count are constants in the flight program, not configuration, against safety invariant 4. Whether they join
  `vehicle.json` is open.
- **Throttle ceiling.** The driver accepts 48-500; the lever configuration in use has a base of 600 and a maximum of 900
  and is refused until it is retuned for the current power train. The ceiling's own status (a bench limit or an ESC
  limit) is open (IDEA-012).
- **Format version carriage.** Where the telemetry format's version number is recorded (in the record, in `meta.txt`, or
  only in the decoder) is open.
- **Session naming without a consumer.** The session name comes from a file the consumer uploads; on-board naming is
  part of IDEA-011.

# Vehicle specification

The vehicle is the code that flies: a hardware-free control core, the flight program for a Raspberry Pi Pico 2 (RP2350,
MicroPython), and the tests of both. This file is the root specification of the vehicle. A consumer (today the test
bench) relies on the "Public surface" section and on nothing else.

Where this file says "not built", the code does not do it yet; the sections that describe the code were checked against
the source.

## 1. Purpose and north star

- **The vehicle is the drone flying free:** a three-axis X-quad flown from a Pico 2, with attitude from the full
  quaternion, cascaded angle and rate loops per axis, an X-quad mixer and upward thrust (IDEA-012). There is one
  vehicle and no other mode.
- **Rigs constrain, the vehicle does not know.** A test rig may free one, two or three degrees of freedom. The vehicle
  runs all its loops whatever the rig holds still; making a locked axis sit at its setpoint (so its loop does not
  saturate) is the rig's business.
- **Before free flight:** on-board arm and disarm, failsafes (loss of link, tilt limit, spin fuse), a flight log and a
  control input that need no PC (IDEA-011). None of this is built. The start-up ramps the motors to the base throttle
  with the control loop off (section 3); on a free frame that is open-loop thrust near hover, and has to become a ramp
  inside the closed loop, with the integrators held until the vehicle is airborne. The first step is specified in IDEA-014:
  commands from an injected receiver, with the flight plan as its stub, and a mixer that keeps control at its limits.

## 2. Scope and non-goals

In scope: everything that runs on the flight Pico, the PC-side helpers that read what the vehicle writes
(`pc/`, section 6), the vehicle's tests, its configuration and the schemas of it (section 5), and the tools that load and
start it (`tools/`, section 7).

Not in scope, and never imported or read by the vehicle:

- the AS5600 encoder and anything that reads it;
- the bench configuration (start angle, encoder settings) and the acceptance specification;
- PC pipeline code: running a flight, preflight, pulling, analysis;
- failsafes and on-board arming (not built, see section 1).

The vehicle's one hook for a bench is the start line output (section 6).

## 3. Architecture

### Layout

- `src/core/` is hardware-free: no `machine`, `utime` or `micropython` imports. It holds the PID controller,
  the X-quad mixer (`mixer.py`), the control core (`control.py`), the fuses (`fuses.py`), the motor start-up (`startup.py`) and the telemetry
  record's definition (`record_format.py`), and is unit-tested on the PC.
- `src/flight.py` is the entry point, started from outside (today by the PC through `mpremote`). `src/motors.py` builds,
  arms and stops the motors, on the Core 1 loop in `src/core1_runner.py`. `src/start_line.py` is the start line output. `src/telemetry/` holds the recorder and the SD card driver.
- `src/board.py` holds the IMU's I2C bus, pins and address, and the SD card's pins; `src/imu.py` brings the IMU up; `src/core/attitude.py` turns a
  quaternion into roll, pitch and yaw and holds the IMU's mounting; `src/imu_axes_check.py` is a readout of the raw three-axis IMU for checking the
  mounting (no motors, no SD card).
- `config/` holds the vehicle's configuration, the two files that are uploaded with the code (section 5).
- `tools/` holds what a PC does to the vehicle on its own, with no bench: `deploy.py` (check the configuration, upload,
  reset) and `pico_run.py` (reset, then run one script), and scripts that run on the Pico: `motor_check.py`,
  `tare.py` (tares the IMU) and `clear_sd.py` (deletes every flight from the SD card).
- `decision/` and `ideas/` hold the vehicle's decision records and backlog, `specification/`
  external reference material.
- `tests/` holds every test of the vehicle: plain pytest, PC only.
- `pc/` holds what a PC-side consumer imports (section 6): CPython only, never deployed. It is hardware-free, never
  imports `src/` modules that need hardware, and is the one place that puts `src/` on a consumer's path.

### Control core

`ControlCore` (`core/control.py`) is a cascaded controller driven once per inner cycle with raw IMU values (the
rotation vector's quaternion, the gyroscope's three readings, the elapsed time, the measured report lag of the rotation
vector). It is built as `ControlCore(vehicle, flight_plan)` from the two parsed configuration files, each a plain
dictionary; it never sees a bench file or a merged dictionary. Everything is in the body's axes (x forward, y right,
z down; roll positive right side down, pitch positive nose up, yaw positive nose right).

- The IMU's mounting, `sensor_orientation.body_from_imu`, a signed permutation with determinant +1, remaps the rotation
  vector and the gyroscope into the body's axes. Roll, pitch and yaw come from the full quaternion (ZYX).
  `ControlCore.attitude` and `ControlCore.body_rates` are those conversions, for a consumer to judge raw IMU values as
  the controller sees them.
- Roll and pitch: the outer angle loops run every `rate frequency / angle frequency` inner cycles. Each computes its
  error as the setpoint minus the angle extrapolated by its rate times the feedforward lead (measured report lag plus a
  fixed actuator lag), and outputs a rate setpoint.
- Roll, pitch and yaw rate loops run every cycle on the calibrated gyroscope; their D terms use the measurement, not
  the error. Yaw has no angle loop: the game rotation vector has no magnetometer, so its yaw drifts; the yaw rate
  setpoint is zero.
- Both loops run on measured time. The flight loop measures each cycle in microseconds and passes it as the rate
  loops' dt; the angle loops' dt is the sum of the cycle times since their previous run. The IMU delivers below the
  configured rate (the loop is skipped while no new gyroscope sample is in), so a fixed nominal period would scale the
  angle loops' I and D terms by the ratio of the two rates.
- Every error is setpoint minus measurement, and a positive output asks for a positive turn. The X-quad mix table
  (`mixer.motors`, one roll, pitch and yaw factor of +1 or -1 per motor, in motor order) says which motors give it;
  each motor gets the base throttle plus its factors times the three outputs, clamped to the throttle range. The
  mounting and the mix table are the only signs.
- The constructor refuses a base throttle that the sum of the three rate output limits would push out of range, a
  mix table that puts torque into the collective throttle, a mounting that is not a rotation, and a rate loop
  frequency that is not a whole multiple of the angle loop's.

### Flight loop

`flight.run()` does one flight:

1. load configuration, check the throttle range against the driver's limits and the telemetry sink, build the control
   core, read the start-up and fuse settings and the duration (refused here, before anything is armed), and with sink `sd` read the
   session name the caller put on the Pico;
2. create the start line output; with sink `sd` mount the SD card, create the session folder and open the log, with
   sink `none` record nothing;
3. bring up the IMU: game rotation vector for the outer loop and calibrated gyroscope for the inner loop at the
   configured rates;
4. start the motors, raise the start line, record the tick at which it was raised, arm (waits until every ESC replies);
5. settle all motors at the minimum throttle, ramp to the base throttle, dwell, as `vehicle.json`'s `startup` section
   sets;
6. run the control loop for the configured duration, or without limit when the duration is null;
7. in `finally`, whatever happened: stop the motors, lower the start line, then, after an abort, print the traceback
   and write `crash.log`, then write `meta.txt`, close the log, print the summary. Each cleanup step is guarded on its
   own. Nothing slow (console, SD card) runs between an abort and the motors' stop: the card may be what failed, and
   the motors hold their last throttle until they are stopped.

The inner loop runs on IMU data delivery: when the IMU has no new packet the cycle is skipped after a short yield, and a
packet without a new gyroscope sample is skipped as well. Two fuses abort the run by raising `FuseTripped`
(`core/fuses.py`), with their limits in `vehicle.json`'s `fuses` section:

- IMU staleness: no gyroscope packet for `imu_stale_ms`, checked on every cycle;
- game rotation vector staleness: no rotation vector report for `grv_stale_ms`, checked on outer ticks, so the angle
  loop never keeps acting on a frozen quaternion while the gyroscope lives on.

No fuse watches the attitude error: a disturbance larger than the vehicle can correct at once, such as a gust, must not
stop the motors. A wrong sign or motor order is therefore not caught in flight; it has to be ruled out before flight.

A death of the motor command loop surfaces in the same way. Garbage collection is time-gated.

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
2. Throttle is 0 or 48-1000. The driver raises on anything else and does not clamp. The configuration is checked before
   arming, and again by the consumer before it reaches the Pico.
3. The control loop has a budget: no reply decoding, `print()`, string formatting or per-cycle allocation inside it.
4. Every algorithm parameter comes from configuration; validation of configuration keys is all or none.
5. Signs come from configuration (the IMU's mounting and the mix table), never from hardcoded negations. All angles and
   rates are in the body's axes (section 5).
6. `src/core/` stays hardware-free.
7. The vehicle reads no encoder and no bench configuration.
8. The Pico reports facts and never judges a run.

## 5. Configuration contract

The vehicle owns two configuration files, `config/vehicle.json` and `config/flight_plan.json`, with their schemas and
validators. They describe this drone and what it is asked to do. A consumer may change their values; it does not define
keys.

- **`vehicle.json`** (the vehicle itself): `loops` (angle: frequency, IMU report, and PID gains, iterm limit and output
  limit for `roll` and `pitch`; rate: the same for `roll`, `pitch` and `yaw`; the rate frequency a whole multiple of
  the angle frequency), `motor` (base, minimum and maximum throttle, integers),
  `startup` (`settle_ms`, `ramp_step`, `ramp_step_ms`, `dwell_ms`: integers, the ramp's step and pause positive, the
  waits zero or more), `fuses` (`imu_stale_ms`, `grv_stale_ms`: positive integers),
  `feedforward` (actuator lag), `sensor_orientation.body_from_imu` (the IMU's mounting), `mixer.motors` (per motor in
  motor order: `roll`, `pitch`, `yaw` factors of +1 or -1; `position` and `spin` as notes for the reader, not read),
  `telemetry` (sink, sample decimation, preallocated log bytes).
- **`telemetry.sink`** is required: `sd` records on the SD card, `none` records nothing and leaves the card's pins alone.
  There is no default and no fallback: with `sd`, a card that does not mount aborts the run.
- **`flight_plan.json`** (the command the vehicle accepts): `setpoint` (roll, pitch and yaw in degrees;
  `yaw_deg` is not used, yaw is held by rate), and `duration_s` (a positive number; null means no limit).

Rules:

- The vehicle reads these two files and no others. The bench's `bench.json` and the acceptance `specification.json` are
  not its business.
- `ControlCore` takes the two files as two arguments: `ControlCore(vehicle, flight_plan)`.
- The tests keep configuration files of their own under `tests/fixtures/` (`vehicle.json`, `flight_plan.json`); the test
  fixture reads only those, so nothing outside this folder is on the test path.
- At the start of a run the vehicle copies its own two files, byte for byte, into the run folder on the SD card. It
  never re-serialises them and never copies a file it does not own.
- Angle convention: every angle and rate in configuration and telemetry is in the body's axes (section 3), except the
  raw quaternion in telemetry, which is in the IMU's axes.
- `tools/deploy.py` runs the whole check (`check_configuration` in `pc/`) before it uploads anything, with the throttle
  limits read from the source of the motor driver it uploads.
- Validation: the pure checking functions in `core/` (motor range, integer throttles, driver range, loop ratio, duration and telemetry
  sink in `control.py`, `read_startup` in `startup.py`, `read_fuses` in `fuses.py`) are the schema's executable part. A change
  to a schema is a change to them in the same commit.

## 6. Public surface

What a consumer may rely on, and what changes with each item. The vehicle is pre-alpha: any item may change, with no
version number, changelog or compatibility path; a change only keeps its paired pieces in step.

| Item | Contract | Changes together with |
|------|----------|-----------------|
| Telemetry record | Little-endian binary: one unsigned 32-bit tick (ms), thirty-three 32-bit floats, four unsigned 16-bit, six unsigned 32-bit. 168 bytes. Fields, frames and units are listed in `src/core/record_format.py`: the raw quaternion (IMU axes), body rates, roll and pitch angle errors and angle-loop terms, rate setpoints, the three rate loops' terms and outputs, throttles M1-M4, cycle times (us), four raw DShot captures. | Defined once, in `src/core/record_format.py`, which the recorder and the decoder both import. A change to the layout changes that module, the recorder's packing call and the round-trip test in the same commit |
| PC decoder | A consumer puts this folder on its path and imports `pc`. `decode_records` turns the bytes of `log.bin` into one tuple per whole record, in `FIELD_NAMES` order; a trailing partial record is ignored. `pc` also gives `FIELD_NAMES`, `RECORD_FMT` and `RECORD_SIZE`. Current state: the DShot captures are returned raw and the consumer converts them to eRPM, because that needs the DShot driver's reply decoder, which is not inside this folder yet (section 7). | The record format. |
| IMU conversions | `ControlCore.attitude` and `ControlCore.body_rates`, exposed to the PC through `pc/`, so a consumer judges raw IMU values exactly as the controller sees them. | The consumer's preflight check. |
| Configuration validators | The motor-range, driver-range, loop-ratio and telemetry-sink checks (with the sink names `SINK_SD`, `SINK_NONE`), `read_startup`, `read_fuses`, and `startup_duration_ms` (how long the start-up after arming takes), exposed through `pc/`; `check_configuration`, all of them in one call; `source_constant`, which reads a limit from the source of a module the PC cannot import. | The schemas (section 5). |
| Deploy tool | `tools/deploy.py`, run or imported: `deploy(full, session)`, `hard_reset()`, `source_uploads()` and `config_uploads()` (what goes to the Pico, and from where), `driver_throttle_limits()`, `longest_arming_ms()`, `COM_PORT`. Nothing else in it is for a consumer. | The files under `src/`: a new module goes on its list. |
| Start line | GPIO 15 output: high from just before arming until the motors are stopped. The run records `line_high_ticks_ms`, the millisecond tick at which the line was raised. The pin is `START_LINE_PIN` in `pc/`. | The consumer's encoder recording. |
| Outcome | One console line `Outcome: completed` or `Outcome: aborted: <reason>`, followed by `key: value` fact lines, inside a summary block. A clean run exits normally; an abort exits non-zero. | The consumer's run report. |
| `meta.txt` | Only with `telemetry.sink` `sd`. In the run folder: `outcome=...` then one `key=value` line per fact (`line_high_ticks_ms`, `arm_ms`, `schedule_behind_count`). | The consumer's puller. |
| Run folder | Only with `telemetry.sink` `sd`: `<root>/<session name>/` on the SD card holding `vehicle.json`, `flight_plan.json`, `log.tmp` or `log.bin`, `meta.txt`, and `crash.log` after a failure. The session name is the consumer's, put on the Pico before the run. | The consumer's puller. |
| Configuration schemas | Section 5. | Their validators, the test fixtures and the consumer's instances. |


## 7. Dependencies

The vehicle deploys itself: `tools/deploy.py` holds the list of files the Pico needs, the vehicle's own and the
drivers'. The drivers themselves are not in the vehicle. The folder that holds the vehicle's folder provides them under
`dependencies/`, shared with whatever else uses them there (today the bench). The vehicle's tests need none of them
(section 8).

The drivers the flight program uses:

- BNO085 IMU driver (`bno08x`, `i2c`), from `dependencies/BNO085`.
- DShot driver (`dshot_pio`, `motor_group`, and the rest of the driver), from `dependencies/DShot/driver`. Which core
  runs the command loop is the application's choice, so the loop is the vehicle's own (`src/core1_runner.py`); nothing
  comes from the DShot repository's test bench.
- PCF8523 real-time clock driver, in `dependencies/PCF8523`: not uploaded, and unused by a flight. It is meant for
  on-board session naming (IDEA-011).
- The SD card driver is part of `src/telemetry/`.
- The AS5600 driver (`dependencies/AS5600`) is not the vehicle's: it belongs to the bench.

## 8. Self-containment rule

`cd flight_controller && python -m pytest` passes with nothing outside this folder on the path: no root configuration
file, no pipeline module, no sibling repository's source. A test that needs the bench, the wingman or the PC pipelines
belongs to the consumer.

## 9. Extraction notes

The folder is to become its own repository, with the bench consuming it as a submodule.

- Use `git filter-repo` on a scratch clone, keeping only this folder's paths. Name both the current paths and the paths
  the files had before the move into this folder (the flight code lived in `src/` and its tests in `tests/` at the
  project root before DR-018), so history from before the rename survives. The root `tests/` folder also held the bench's
  tests until they moved to `bench/tests/`, so the old `tests/` paths have to be named file by file, not as a folder. Do not use `git subtree split`: it follows one path name and loses the history of
  files that were renamed into it.
- After the filter, the folder's contents become the repository root; check that the self-containment rule holds there.
- The drivers stay with the consumer, in `dependencies/` next to the vehicle's folder (section 7). Whether the vehicle's
  repository also pins the versions it was tested with is open (section 10).
- Name the other old paths too: the configuration files, `decision/`, `ideas/`, `specification/` and `tools/`
  were at the project root (the first five shared with the bench, so file by file), and the deploy tools in
  `pipelines/flight-runner/scripts/`.
- Run the tests in the extracted clone before the extraction is declared done.

## 10. Open questions

Not settled by the code as it stands:

- **Placeholders.** `config/vehicle.json` holds the frame's IMU mounting as checked by hand for the rotation vector and
  the gyroscope (axes and signs, not angles), and the motor positions and spin directions as seen by spinning each motor
  alone. The gains and the base throttle are placeholders, unchecked on hardware. `tests/fixtures/vehicle.json` is the
  tests' own configuration: its IMU mounting and motor order are not the frame's.
- **Arming and the closed-loop start-up** (section 1, IDEA-011), which also wait on the choice of control link.
- **Driver versions.** Nothing in this folder says which versions of the drivers the vehicle was tested with; today the
  consumer's submodules do.
- **Loop allocation.** The flight loop hands the throttle tuple from `ControlCore.step()` to the motor group as it is,
  without building a list. The loop still allocates: `step()` returns a new tuple, `quaternion_to_euler_deg` returns one on every outer cycle, the driver's `set_all_throttles`
  builds a checked list on every call, and MicroPython boxes every float result on the heap. Removing the driver's list
  needs a change to its API; the floats cannot be avoided in Python. Safety invariant 3 holds for what the
  vehicle's own code can control.
- **Throttle ceiling and hover.** The driver accepts 48-1000, a limit of its own and not the ESC's. How far up the
  vehicle may use it, and the hover throttle, are open (IDEA-012).
- **Session naming without a consumer.** The session name comes from a file the consumer uploads; on-board naming is
  part of IDEA-011.

# DR-018: Bench and Vehicle Separation

**Status:** Implemented in code, 2026-12-04. Bench verification pending (encoder rewire, recorder smoke run, first preflight sweep).
**Relates to:** DR-002 (telemetry logging), DR-005 (encoder as ground truth), DR-016 (deterministic telemetry I/O), DR-017 (PC-orchestrated runs, start line)

## Problem

The goal of the project is a drone that flies without the bench. Until now one Pico did two jobs that free flight pulls
apart:

- it flew the lever (IMU, cascaded PID, motors, flight log);
- it recorded bench ground truth: the AS5600 at the pivot was read in every inner control cycle, on the I2C bus the
  BNO085 uses, and logged with every record.

The encoder was not telemetry only. An in-flight fuse compared the gyro rate with the encoder's rate and aborted on
incoherent signs. So the flight code could not run without the bench, and the bench cost the control loop one I2C read
per cycle.

The configuration mixed the two as well. The control core read the IMU's orientation from the bench section, and the
flight log settings also sat under the bench section.

## Decision

### 1. The flight controller is its own folder, on its way to its own repository

The code that will fly (control core, motors, flight loop, flight log) lives in `flight_controller/`, as `src/` (everything that flies on the drone) and `tests/` (every test of it). It reads only the
`session` and `vehicle` sections of the configuration and knows nothing about the encoder. Bench-only code lives
outside it: the encoder recorder under `bench/` and the run orchestration under `pipelines/`.

The configuration file stays one file at the project root, the single source of truth for a run. It changes as follows:

- the IMU orientation moves to `vehicle.sensor_orientation`;
- the flight log settings move to `vehicle.telemetry`;
- `bench` keeps only what the bench needs: the start angle, and the encoder's centre, sign and sampling rate.

### 2. The encoder is recorded by the wingman

The AS5600 moves to the wingman, the bench's second Pico 2 that the DShot bench already uses to record the ESC signal
lines. It runs a Flight Benchy program of its own, not the DShot observer, so the DShot submodule does not change.

**Time base.** It is the start line (GPIO 15) the flight Pico already drives, high from just before arming until the
motors are stopped:

- the recorder counts its sample times from the line's rising edge;
- the flight Pico reports the millisecond tick at which it raised the line;
- the PC places every encoder sample on the flight's time axis from that one fact.

The observer's own measurements put the two boards' clocks within a few ppm of each other, which is negligible over a
flight.

**Stream.** Samples stream over USB as text, each with a running index. A lost sample therefore shows as a gap, and a
missing end line shows as a cut-off recording; either makes the recording invalid. Raw counts only: centre and sign are
applied on the PC.

**Merge.** The PC inserts the interpolated encoder angle into `log.csv` at the column position the flight Pico used to
log it. The analysis keeps reading the same columns, and older runs stay as they are. The full-rate recording is kept
next to it.

**No ground truth, no flight.** A run does not start without the wingman connected. A flight whose recording is
incomplete is not analysed: its session records the failure.

### 3. A preflight sweep replaces the in-flight sign fuse

The sign coherence of IMU and encoder is a property of the assembled bench, not of a flight, so it is checked before
each flight instead of during it. The sweep takes the place of the open-loop position reset:

- each motor in turn (M2, M1, M4, M3) pushes its lever end down to the end stop;
- the last push leaves the lever at the start position of a flight;
- the IMU is sampled into memory with no I/O while the motors run, and the wingman records the encoder.

The PC then checks:

- that each motor pushed its own lever end down;
- that the IMU angle and rate follow the encoder. The IMU is converted by the flight controller's own control core, and
  the thresholds are shared with the flight analysis's invariants, so preflight and analysis judge with one set of
  numbers;
- the lag between gyro rate and encoder rate, as a warning. It shows whether the two boards' samples line up;
- that the lever ended at the start position.

A failed preflight stops the run before any closed-loop flight. The same check runs on its own after a reassembly, so
the motor-to-end mapping is no longer judged by eye.

## Alternatives Considered

- **Keep the encoder on the flight Pico and make it optional.** Rejected. The flight code would still carry a bench
  sensor and a bench config path, and the per-cycle I2C read would stay on the IMU's bus on the bench, where every
  flight is measured.
- **Extend the DShot observer with an encoder channel.** Rejected for now. It changes the DShot submodule's stream
  format under that repository's rules, and the observer's design takes its wiring from the DShot scenario file. Wire
  recording during flights can come back as a separate step.
- **A third Pico for the bench recorder.** Rejected: more wiring for no gain while the wingman is idle during flights.
- **Keep the coherence fuse, fed over a link from the wingman.** Rejected: a sign error is a property of the assembly,
  found before a flight once, not something that changes during one.
- **A sweep by hand.** Rejected: it cannot run unattended inside a run, and it would not check the motor-to-end mapping.

## Consequences

### Positive

- The flight controller runs with no bench attached, which is the first prerequisite of free flight.
- One I2C read per inner cycle leaves the control loop. The effect on cycle timing is measured on the first flight
  (`DT_MS`, `MAX_DT_MS` against the last flight before the change), not assumed.
- Every flight starts from a checked bench: signs, motor mapping and start position, from the encoder, not by eye.
- The analysis does not change: `ENC_ROLL` arrives in the same column.

### Negative / Trade-offs

- Every run needs the wingman, and the AS5600 has to be rewired to it.
- The encoder's time alignment rests on one reported tick and two crystals. The preflight's lag check is what shows
  whether it holds.
- The sweep's throttle values come from the old position reset and are provisional for the new power train.
- The wingman runs one program at a time: no DShot wire recording during a flight yet.
- The tare tool no longer shows IMU against encoder. The next preflight sweep shows it.

## Verification

- PC tests:
  - the encoder stream (parsing, loss detection, degrees against the AS5600 driver's own code, time alignment);
  - the merge into a pulled `log.csv`;
  - the preflight check on synthetic sweeps: a good sweep, a flipped IMU sign, swapped motors, misaligned clocks;
  - the configuration checks and the loading of configs from before the split.
- Bench, in order, each with the owner's go:
  - the encoder rewired to the wingman;
  - a full deploy;
  - the preflight on its own;
  - one full run, checking that the preflight passes, the encoder recording is complete, `log.csv` carries `ENC_ROLL`,
    and the analyser's sign invariants pass on the merged data;
  - with the IMU sign deliberately flipped in the config, the preflight must refuse the run.

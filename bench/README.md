# Test bench

The equipment around the flight controller: a single-axis lever with two motors at each end and an encoder at its pivot
as ground truth, a second Pico that records the encoder, and the PC programs that run, check and judge a flight.

What the bench expects from the flight controller is in [SPEC.md](SPEC.md). The drone itself, its pins and its power are
in [flight_controller/README.md](../flight_controller/README.md).

The runner, the preflight and the analysis were written for the lever. The flight controller is a three-axis X-quad now,
and they have not followed: some of their tests fail, and a bench flight needs an SD card
(`telemetry.sink` `sd`).

## Hardware

- **AS5600 Magnetic Encoder** — 12-bit absolute position at pivot (ground truth reference, ~0.088° resolution); bench equipment, read by the wingman, not by the flight Pico (DR-018)
- **Wingman** — the second Pico 2 from the [DShot](../dependencies/DShot) test bench. In every run it records the AS5600 encoder (`bench/recorder/encoder_recorder.py`), timed from the flight Pico's start line on GPIO 15; on the DShot bench it also records every DShot frame and reply on the wire
- **Power Distribution Board** — Motor power supply
- **4x BETAFPV LAVA 1104 7200KV motors** with Gemfan 2218 three-blade props, two per lever end

## Mechanical Setup

Carbon fiber drone frame (10 g) on a 3D-printed PETG subframe (8 g) forming a swinging lever pivoting around a central axis. Motor shaft separation: **6.5 cm**. Frame has 4 motor mounts, all in use: two motors per lever end (M1+M3 and M2+M4), driven as pairs. The motors produce **downward** thrust (inverted for safety — bench can't fly off the desk). Differential thrust creates torque to control lever angle. Mechanical range is approximately ±50°.

### Sign convention

Thrust pushes the motor's end **down**. Every angle in code, config and telemetry is in encoder convention:

| Motor | GPIO | Lever end | Encoder angle with that end at the restrictor |
|-------|------|-----------|-----------------------------------------------|
| M1    | 6    | M1 end    | positive (`start_angle_deg` in `bench.json`) |
| M2    | 7    | M2 end    | negative |
| M3    | 8    | M1 end    | follows M1 |
| M4    | 9    | M2 end    | follows M2 |

- Positive angle: M1 end lower. Negative angle: M2 end lower.
- To raise a low M1 end, give M2 (and M4) more throttle.
- Sensor signs are set in `sensor_orientation.body_from_imu` in `vehicle.json` (the IMU) and `encoder.invert` in `bench.json`. There are no hardcoded negations.
- The preflight sweep checks the signs and the motor-to-end mapping from the encoder before every flight; after a reassembly it is run on its own (`bench/flight-runner/preflight.py`).

### Pin assignments

Wingman (same GPIO number as the flight Pico on every shared line, and a shared ground):

| GPIO | Function |
|------|----------|
| 0, 1 | I2C bus 0 SDA, SCL: AS5600 (`0x36`) |
| 6-9 | ESC signal lines, recorded by the DShot bench's observer (not during a flight) |
| 15 | Start line from the flight Pico (input) |

The encoder's pins are set in `flight-runner/scripts/record_encoder.py`.

## How a run works

- **Runs (`bench/flight-runner/`, DR-017).** The PC does the whole run, after the DShot test bench's model:
  - names the session and creates its folder and `session.json`;
  - runs the tests and validates the config;
  - checks that the wingman is connected and deploys config + session name;
  - runs the preflight sweep: each motor pushes its lever end down while the wingman records the encoder, and the PC
    checks the motor-to-end mapping, that the IMU follows the encoder, and that the lever ends at the start position;
  - runs the flight with the wingman recording the encoder, pulls the session, and merges the encoder into `log.csv`;
  - runs the analysis (`bench/flight-analyser/`: gate -> plots -> invariants -> verdict -> diagnose -> report).

  The Pico reports facts; the PC judges.

### Standard run

Each run starts with the **M1 end down** on the restrictor. The controller lifts the lever into the tolerance band around the setpoint (`specification.json`, `tolerance_deg`) and holds it there. The KPIs and their pass/good/excellent thresholds are in `specification.json` (DR-015). Re-tare the IMU at the start of each session with the precision jig and bubble level (residual ~0.10°).

### Session folders

The flight Pico writes its files to a folder on its SD card, named by the PC (`session_name.txt`).

`pull_flights.py` copies it to `test_runs/flights/<session>/`:
- it adds `bench.json` and `specification.json`, copied raw from `bench/` (the vehicle never holds them);
- it decodes `log.bin` to `log.csv`, including `ERPM_M1..M4`;
- it folds `meta.txt` into `session.json`;
- it inserts `ENC_ROLL` into `log.csv` from the wingman's recording (`encoder_stream.txt`, kept at full rate in
  `encoder.csv`), and records the outcome in `session.json` (`encoder`, or `record_failure`). A session pulled again
  by hand is merged the same way.

`run.py` adds `run.log` (the Pico's console), the wingman's `encoder_stream.txt`, and the preflight's files
(`preflight.json`, `preflight_imu.csv`, `preflight_encoder.csv`).

The analysis lands in `analysis/`.

### Configuration

Each file is the source of truth for its own keys and is copied raw into the session folder, never re-serialised.

- `bench.json`: `start_angle_deg`, `encoder` (`axis_center`, `invert`, `sample_hz`), read by the PC and the wingman. Never uploaded to the flight Pico; the PC places it in the session folder at pull time.
- `specification.json`: the acceptance thresholds, placed in the session folder the same way.

`check_config.py` validates `bench.json` together with the flight controller's own two files.

## Running it

Commands are run from the project root, after a full deploy of the flight controller.

- **Run a bench flight:** `python bench/flight-runner/run.py`. It names the session, validates the config, checks the wingman, deploys the config, runs the preflight sweep, runs the flight with the encoder recorded, pulls the telemetry, merges the encoder and analyses it. Its result is one JSON line.
- **Preflight on its own** (after a reassembly): `python bench/flight-runner/preflight.py`.
- **Record the encoder by hand:** `python bench/flight-runner/scripts/record_encoder.py --out <file> --max-record-s <s>` waits on the wingman for the start line.
- **Tests:** `python -m pytest bench/tests`.

## Status

- The bench has not flown since its encoder moved to the wingman (DR-018). Rewiring it and the first preflight are open.
- Its programs still expect the lever, and the flight controller is a three-axis X-quad. `python -m pytest bench/tests` shows
  where they disagree.
- Results measured on the lever say nothing about the drone: it is not attached to a rig, and its dynamics are different. They
  were removed from the documents and are in the git history.

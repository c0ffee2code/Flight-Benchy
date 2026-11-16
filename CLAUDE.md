# CLAUDE.md

This file provides guidance to Claude Code (claude.ai/code) when working with code in this repository.

## Project Overview

Test bench for learning flight control systems, built around a Raspberry Pi Pico 2. The goal is to experiment with sensor fusion, control loops, and motor control in a controlled single-axis environment before applying concepts to real drones.

**Mechanical Setup:** Carbon fiber drone frame (10 g) + PETG subframe (8 g) forming a swinging lever. Motor shaft separation 6.5 cm. 4 motor mounts, all 4 installed: two motors per lever end (M1+M3, M2+M4) on one 4-in-1 ESC provide differential thrust for attitude control (DR-017). Previous frame: 125 g aluminum + PLA, 18.5 cm arm (retired 2026-04-03). A power distribution board supplies the motors.

**Sensor Strategy:**
- **AS5600 magnetic encoder** at the rotation center serves as ground truth reference due to its high precision (~0.09°) and near-instant position output
- **BNO085 IMU** provides the sensor input that a real flight controller would use. Two concurrent reports are enabled: **GRV** (game rotation vector, 0x08) for the outer angle loop — drift-free via gyro+accel fusion; **calibrated gyroscope** (0x02) for the inner rate loop — bias-compensated, ~1–2ms latency. Rates come from `vehicle.loops.{angle|rate}.frequency_hz` in config.json (currently 100 Hz and 300 Hz). See DR-010.

## Development Approach

**Completed:**
- M1 — Single-axis PI(D) controller with AS5600 encoder, validated on hardware. Lever holds at 0° within ±3°. See `decision/DR-001-pid-lever-stabilization.md`.
- M2 — BNO085 IMU as primary PID input (game rotation vector). AS5600 encoder is telemetry-only ground truth. Quaternion telemetry format. BNO085 calibrated (accel/gyro/mag) and tared — DCD and tare persisted to flash. MAE dropped from 22 deg to 2.87 deg. See `decision/DR-005-bno085-pid-input.md`.
- M2a — Black box telemetry logging to SD card via SD card + PCF8523 RTC breakout boards. RTC-timestamped filenames, `ticks_ms` row timing, CSV format. See `decision/DR-002-telemetry-logging.md`.
- M3 — Mixer extraction (`LeverMixer` in `mixer.py`) + telemetry reorganization into `telemetry/` package. Authored source consolidated under `src/`.
- DR-004 — Operator interface: LCD disconnected (resolves SPI0 conflict), buttons + RGB LED only. Motors moved to GPIO 10/11, RGB LED on GPIO 6/7/8. Standard MicroPython firmware. *(Superseded by DR-017: Display Pack removed.)*
- M4 — Cascaded PID (angle + rate loops). GRV (50 Hz) for outer loop, calibrated gyro (200 Hz) for inner loop. Baseline 2026-02-22: **0.36° MAE** (3× improvement over 1.12°) after BNO085 re-calibration, correct tare, AXIS_CENTER correction (422→411→406 via precision 3D-printed jig). Post-baseline: lever mechanically balanced, `angle_pid ki=0.05 iterm_limit=5` added — lever now holds true horizontal with 0.00 Hz oscillation and symmetric motor output. See `decision/DR-008-cascaded-pid.md`, `decision/DR-010-grv-calibrated-gyro-dual-report.md`.
- **Post-rebuild retuning (2026-04-07)** — Full PID retuning on new CF frame after mechanical rebuild invalidated all previous gains. Inverted tracking diagnosed (AXIS_CENTER 406→275). Force budget analysis: frame is precisely balanced; ~18g of resistance at −59° is wire tension + bearing friction (cables routed outside rotation axis, no slip ring). Found `angle_kp × start_error ≥ ANGLE_RATE_LIMIT` must hold for authority at start position. Systematic tuning: angle_kp 1.0→3.5, angle_kd 0.1→0.3, iterm_limit 30→100. Baseline (run `2026-04-07_16-19-21`): **6.90° HoldMAE, 1.3s reach, 124.8s hold, 0.05 Hz oscillation**. See `decision/DR-008-cascaded-pid.md` Amendment 2026-04-07.
- **Settling oscillation fix (2026-05-14)** — Bimodal settling mode diagnosed: ~1/3 of runs produced T_s ≈ 79–91s instead of the usual 17–27s. Root cause: angle PID I-term accumulated 10–29 deg/s during approach with `iterm_limit=100`; large residual at setpoint crossing drove overshoot ≥19% and a slow ring-down. Fix: `angle_kd` 0.3→0.5, `iterm_limit` 100→5. Confirmed over 3 consecutive flights: T_s 17–26s, overshoot 11–14%, HoldMAE_s 1.9–3.3°. expo=0.3 was tested and rejected (removed approach braking, worsened overshoot). See `tuning/2026-05-14-reduce-oscillation-hold-60s.md` and `decision/DR-008-cascaded-pid.md` Amendment 2026-05-14.

**Tolerance-band tightening (2026-05-18 to 2026-05-30)** — Session `2026-05-18-tolerance-band-9deg.md` (Abandoned). Objective: demonstrate all KPIs pass at ±9° band. Config improved: `angle_kp` 3.0→3.5, `angle_ki` 0.05→0.10 — produced 3 clean passes (T->SP 3.7–4.6s, hold 101–117s, HoldMAE 1.0–2.7°). Confirmation abandoned after 9 consecutive failures revealed root cause: wire harness state (no slip ring) shifts mechanical equilibrium each reset, changing IMU-ENC bias. Passes require IMU-ENC bias < −1.45°; failures occur above this threshold. ±9° is achievable but not reliably demonstrable until wire management or IDEA-003 (fixed-frame IMU noise measurement) resolves the mechanical variability. GRV@100Hz showed promising enc_range consistency but experiment was confounded. `specification.json tolerance_deg` reverted to 10.0.

**Current focus:** migration to bidirectional DShot with four motors (DR-017, branch `feature/bidir-dshot-4-motors`): code done, bench verification pending (deploy, motor check, position reset, refused-config run). Next: retune throttle range and gains for the new power train -- the current `vehicle.motor` values (base 600, max 900) and rate `output_limit=300` belong to the old motors and are refused by `check_config.py` (48-500 range) before anything reaches the Pico, so no closed-loop flight runs until then. Previous focus (IDEA-003, IMU-ENC bias across re-mounts) resumes after retuning; the gains and baselines below are for the old power train.

**Roadmap (see README.md for full details):**
- M5: Multi-axis control (depends on hardware evolution)

## Hardware Components

- **Raspberry Pi Pico 2** - Main microcontroller
- **BNO085 IMU** - 9-axis IMU with onboard sensor fusion, provides quaternion output
- **AS5600 Magnetic Encoder** - 12-bit absolute position encoder (reference sensor)
- **Skystar KM55A2 4-in-1 ESC** on **AM32 2.22** - bidirectional DShot600 on GPIO 6-9 (ESC channels 1-4), driven via PIO; the DShot test bench's hardware (see DR-017)
- **4x BETAFPV LAVA 1104 7200KV motors** with Gemfan 2218 three-blade props - M1/M3 on one lever end, M2/M4 on the other
- **Adafruit Micro SD SPI Breakout** ([#4682](https://www.adafruit.com/product/4682)) - MicroSD via SPI0, 3V only
- **Adafruit PCF8523 RTC Breakout** ([#5189](https://www.adafruit.com/product/5189)) - RTC on I2C Bus 0; no longer read by a flight (the PC names each session, DR-017)
- **Wingman** (second Pico 2, from the DShot bench) - records every DShot frame and reply on the wire; start line on GPIO 15. Not yet integrated into runs.
- **Power Distribution Board** - Motor power supply

## Project Structure

```
├── src/                 # Authored flight control source (deployed to Pico)
│   ├── flight.py        # Entry point (run via `mpremote run` from the PC): control loop, fuses, outcome report
│   ├── motors.py        # Four bidirectional DShot motors: build, arm, stop (Core 1 command loop)
│   ├── core/            # Hardware-free control logic (unit-tested on the PC)
│   │   ├── control.py   # ControlCore (cascaded PID, signs, feedforward), config range checks
│   │   ├── pid.py       # PID controller with anti-windup and term introspection
│   │   └── mixer.py     # LeverMixer — differential thrust, M3 follows M1, M4 follows M2
│   ├── config.json      # Active configuration (deployed to Pico)
│   ├── specification.json  # KPI acceptance thresholds (deployed to Pico)
│   └── telemetry/
│       ├── recorder.py  # TelemetryRecorder, SdSink
│       └── sdcard.py    # SD card SPI driver (micropython-lib, with stop bit fix)
├── pipelines/
│   ├── flight-runner/   # Deploy and run scripts (COM7)
│   │   ├── run.py
│   │   └── scripts/     # deploy.py, check_config.py, pull_flights.py, pico_run.py (reset + run),
│   │                    #   reset_position.py, motor_check.py
│   └── flight-analyser/ # Post-flight analysis pipeline
│       ├── run.py       # Orchestrator: gate -> plots -> verdict -> diagnose -> report
│       ├── scripts/     # gate.py, plots.py, verdict.py, diagnose.py, report.py,
│       │                #   configuration_loader.py, specification_loader.py,
│       │                #   flight_data_loader.py
│       └── templates/   # Report templates
├── dependencies/
│   ├── AS5600/          # Git submodule: github.com/c0ffee2code/AS5600
│   │   └── driver/as5600.py
│   ├── BNO085/          # Git submodule: github.com/c0ffee2code/BNO085
│   │   └── src/
│   │       ├── bno08x.py
│   │       └── i2c.py
│   ├── DShot/           # Git submodule: github.com/c0ffee2code/DShot (driver + the DShot test bench)
│   │   ├── driver/      # dshot_pio, motor_group, capture_mailbox, gcr_decode, dshot_profiles
│   │   └── tests/bench/ # core1_runner, wingman/main_pico/start_line (used by this project)
│   └── PCF8523/         # Git submodule: github.com/c0ffee2code/PCF8523
│       └── src/pcf8523.py
├── .claude/
│   ├── commands/        # Skill trigger files (analyse-flight, deploy, run-flight, etc.)
│   └── skills/
│       └── tune-config/ # Skill: structured PID tuning sessions with iteration tracking
├── tools/               # Pico utilities (run on the Pico with mpremote)
│   ├── tare.py          # IMU tare calibration with before/after comparison
│   └── clear_sd.py      # Wipe the SD card's flights directory
├── test_runs/           # Copied run folders from SD card for analysis
│   └── flights/
│       └── YYYY-MM-DD_hh-mm-ss/  # One folder per run
│           ├── config.json        # Config snapshot for this run
│           ├── specification.json # Spec snapshot for this run
│           ├── session.json       # Written by run.py: command, git state, outcome, device facts (meta.txt)
│           ├── run.log            # The Pico's console for the flight
│           ├── log.csv            # Telemetry CSV
│           └── analysis/          # Generated by flight-analyser pipeline
├── tuning/              # Structured tuning session logs (produced by tune-config skill)
├── ideas/               # IDEA-NNN improvement proposals
├── decision/            # Decision Records (DR-001 through DR-017)
└── specification/       # Hardware datasheets and reference docs
```

**Deployment:** `deploy.py --full` uploads source and config to the Pico root (flat, except `core/`), removes stale files of earlier layouts, and hard-resets the Pico; without a flag it uploads config only. The file list is `SOURCE_FILES` in `pipelines/flight-runner/scripts/deploy.py`: `src/flight.py`, `src/motors.py`, `src/core/*`, `recorder.py`, `sdcard.py`, the AS5600 and BNO085 drivers, the DShot driver (`dshot_pio`, `motor_group`, `capture_mailbox`, `gcr_decode`, `dshot_profiles`) and two DShot bench helpers (`core1_runner`, `start_line`). There is no `main.py`: nothing runs at power-up.

**Running a flight:** `pipelines/flight-runner/run.py` (the run-flight skill), modelled on the DShot bench: the PC names the session and creates its folder + `session.json` first, runs the tests, validates the config (refused here, before anything reaches the Pico), deploys config + `session_name.txt` (hard reset), resets position, hard-resets, runs `src/flight.py` with `mpremote run` (console teed to `run.log`), pulls that session and analyses it. The Pico reports facts (console `=== Summary ===` / `Outcome:` line, `meta.txt`); the PC judges.

## Architecture

### Telemetry (`src/telemetry/`)

- `recorder.py` — Telemetry pipeline:
  - `TelemetryRecorder` — facade called from the main loop. Handles decimation and binary struct encoding, delegates I/O to `SdSink`. A session ends in one of two ways: `end_session()` on clean completion, or `write_crash_log(exc)` on failure (writes a traceback to `crash.log` in the session folder). Binary record format `_RECORD_FMT` in `recorder.py` (mirrored in `pull_flights.py`; a test checks they match): 112 bytes, ending with each motor's latest raw bidirectional DShot capture (4×uint32). Decoded to CSV by `pull_flights.py` on the PC side, the captures into `ERPM_M1..ERPM_M4` (empty = no valid reply, 0 = AM32 "not running").
  - `SdSink` — owns the full SD card lifecycle (SPI init, mount, directory create, write, unmount). `init_session(session_name)` receives the name the PC chose (`session_name.txt`). Creates `/sd/flights/<session_name>/` and pre-allocates `log.tmp` to `bench.telemetry.preallocate_bytes`; all writes go to `log.tmp` during the session. At `close()`, copies the actual bytes to `log.bin` and removes `log.tmp` (`_finalize_log()`). Also copies `config.json` and `specification.json` raw; writes `crash.log` on failure and `meta.txt` (outcome + device facts) at the end.
- `sdcard.py` — SD card SPI driver from micropython-lib with a stop bit fix (`crc | 0x01`). The upstream driver omits the mandatory end bit in the SPI command frame, which causes some cards to reject all commands after CMD8.

### AS5600 Encoder (`dependencies/AS5600/driver/as5600.py`)

Magnetic rotary encoder driver. Key function: `to_degrees(raw_angle, axis_center)` converts raw 12-bit readings to degrees relative to a calibrated center position. Includes low-latency filter configuration and diagnostic telemetry.

### BNO085 IMU (`dependencies/BNO085/src/`)

- `bno08x.py` - BNO08x driver with SHTP protocol, interrupt-driven sensor updates, quaternion/euler output, and precise timestamp tracking.
- `i2c.py` - I2C transport layer for BNO08x. Handles non-standard clock stretching and fragment reassembly.

### Motor Control (`src/motors.py`, `dependencies/DShot/driver/`)

- `motor_group.py` (`MotorGroup`) - the driver's public API: arming (non-blocking, at least 2 s, then every bidirectional ESC must reply steadily), throttles (0 or 48-500; anything else raises), latest raw reply capture per motor, decode. It neither runs a loop nor stops motors.
- `dshot_pio.py` - `BidirectionalDShot` per motor: TX state machine + the one above it as reply receiver. Layout: pairs (0,1), (2,3) in PIO0 and (4,5), (6,7) in PIO1.
- `src/motors.py` - builds the four motors, runs `MotorGroup.update()` on Core 1 every 1045 us (`Core1Runner` from the DShot bench), arms with a timeout that reports per-motor reply status, and stops via `fast_stop` (throttle 0 through the live loop, stop the loop, then `deactivate()`). Every exit path of `flight.py` goes through it.
- The throttle range must lie inside 48-500: `check_config.py` refuses a config on the PC before anything reaches the Pico (limits read from the driver source), and `flight.py` repeats the check before arming.
- No motor spin fuse yet: a first in-loop version was removed as too costly (backlog: `ideas/IDEA-010-motor-spin-fuse.md`). The rule for a real eRPM lives in `motors.real_erpm()`.

### Standard Test Convention

Each standardised run starts with **M1 end down** (lever resting on the restrictor). The algorithm must lift the lever to within ±10° of horizontal (0°) and hold it there. KPIs measured from this starting condition:

- **Reached**: did the encoder enter ±10° at any point?
- **T→0**: seconds from run start to first entry into ±10°
- **HoldMAE**: encoder MAE from first reach to end of run
- **T@0**: total seconds spent within ±10°

Re-tare the IMU at the start of each session using the precision jig + bubble level (jig-measured residual: ~0.10°).

### Folder-per-run Convention

Each stabilisation session creates a directory on the SD card, named by the PC (`session_name.txt`):
```
/sd/flights/YYYY-MM-DD_hh-mm-ss/
    config.json        # Raw copy of config.json from Pico root (source of truth)
    specification.json # Raw copy of specification.json
    log.tmp            # Binary telemetry — present during session, removed at close
    log.bin            # Binary telemetry — exact size, present only after clean close
    meta.txt           # Outcome + device facts; folded into session.json on the PC
    crash.log          # Traceback, only after a failure
```
`pull_flights.py` decodes `log.bin` to `log.csv` when copying to `test_runs/flights/` on the PC. Mid-session pulls find `log.tmp` (unsupported). The local `test_runs/flights/YYYY-MM-DD_hh-mm-ss/log.csv` is the PC representation.

`config.json` is uploaded to the Pico before a run (via the deploy skill) and copied as-is to the run folder by `SdSink.init_session()`. It is the single source of truth — no serialisation from Python objects. Top-level structure: `session` (duration_s and setpoint.{roll_deg, pitch_deg, yaw_deg} — per-run parameters), `vehicle` (loops.{angle|rate}.{frequency_hz, imu_report, pid}, motor, feedforward — algorithm parameters that stay fixed across sessions), `bench` (encoder, sensor_orientation with encoder_invert/imu_invert; telemetry with sample_every/preallocate_bytes — bench hardware config). Parsed with `json` on desktop.

## Motor and Encoder Sign Convention

Motors are mounted such that **thrust pushes the motor end DOWN** (confirmed by single-motor test 2026-04-06: M1 alone → M1 end descended to restrictor).

| Motor | GPIO | Lever end | Encoder at lowest position |
|-------|------|-----------|---------------------------|
| M1    | 6    | M1 end    | positive (see bench.start_angle_deg in config.json) |
| M2    | 7    | M2 end    | negative (symmetric)      |
| M3    | 8    | M1 end    | (follows M1)              |
| M4    | 9    | M2 end    | (follows M2)              |

The thrust direction and this mapping must be re-confirmed on the four-motor power train (motor-check skill) before closed-loop flights.

- **Positive encoder angle** → M1 side is lower, M2 side is higher
- **Negative encoder angle** → M2 side is lower, M1 side is higher
- To correct M1 being low (positive angle): increase M2 throttle → M2 pushes down → lever pivots → M1 rises
- The error computation in `src/core/control.py` (`feedforward_roll = (imu_roll + ff_sign * gyro_x * lead_s) - setpoint`, with `lead_s` = measured GRV lag + `feedforward.actuator_lag_ms`, then `ang_err = err_sign * feedforward_roll`) implements this; the signs come from `vehicle.signs` in config.json (DR-006)

## Key Constants

Algorithm and bench parameters live in `src/config.json` (`vehicle.loops.*`, `vehicle.motor`, `vehicle.feedforward`, `bench.encoder.axis_center`, `bench.sensor_orientation`). Pins and fuse thresholds are named constants in `src/flight.py` and `src/motors.py`.

## I2C Addresses

- AS5600 encoder: `0x36`
- BNO085 IMU: `0x4a`
- PCF8523 RTC: `0x68` (not read by a flight)

## Pin Assignments

Pin constants are defined in `src/flight.py` (I2C, IMU, SD), `src/motors.py` (motors) and the DShot bench's `start_line.py` (GPIO 15):

| GPIO | Constant | Function |
|------|----------|----------|
| 0 | `PIN_I2C0_SDA` | I2C bus 0 SDA — sensors (AS5600 + BNO085; PCF8523 RTC also on the bus) |
| 1 | `PIN_I2C0_SCL` | I2C bus 0 SCL |
| 2 | `PIN_IMU_RST` | BNO085 reset |
| 3 | `PIN_IMU_INT` | BNO085 interrupt |
| 6 | `PIN_MOTOR1` | Motor 1 DShot (ESC channel 1) |
| 7 | `PIN_MOTOR2` | Motor 2 DShot (ESC channel 2) |
| 8 | `PIN_MOTOR3` | Motor 3 DShot (ESC channel 3) |
| 9 | `PIN_MOTOR4` | Motor 4 DShot (ESC channel 4) |
| 15 | `START_PIN` | Wingman start line: high from just before arming until the motors are stopped |
| 16 | `PIN_SD_MISO` | SD card breakout MISO (SPI0) |
| 17 | `PIN_SD_CS` | SD card breakout CS (SPI0) |
| 18 | `PIN_SD_SCK` | SD card breakout SCK (SPI0) |
| 19 | `PIN_SD_MOSI` | SD card breakout MOSI (SPI0) |

## Code and Documentation Style

**Documentation must stand alone.** A reader has only the source file — not the review meeting, not the session log, not the ticket tracker. Never anchor documentation to external tracking artifacts: review finding IDs (F1, QA-F2), ticket numbers, issue IDs, or session dates carry zero information outside the event where they were created and rot immediately.

Write the constraint, invariant, or expected behavior directly. The artifact ID belongs in the commit message or review notes — not the source file.

| Don't | Do |
|-------|----|
| `"""F1: feedforward must improve on raw GRV."""` | `"""feedforward must improve on raw GRV."""` |
| `# float division — QA-F2` | `# float division` |
| `def test_f7_invariant()` | `def test_motor_range_fits_config()` |
| `def _i10(fd, lead_ms, ff_sign)` | `def _check_feedforward_direction(fd, lead_ms, ff_sign)` |

This applies to all identifiers, not just docstrings. A name like `_i10` is an opaque serial number; `_check_feedforward_direction` tells you what the function does without any external reference.
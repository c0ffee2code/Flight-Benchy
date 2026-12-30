# Flight Benchy

Test bench for learning flight control systems, built around a Raspberry Pi Pico 2. Experiment with sensor fusion, control loops, and motor control in a controlled single-axis environment before applying concepts to real drones.

## Hardware

- **Raspberry Pi Pico 2** — Main microcontroller (RP2350, dual-core)
- **AS5600 Magnetic Encoder** — 12-bit absolute position at pivot (ground truth reference, ~0.088° resolution); bench equipment, read by the wingman, not by the flight Pico (DR-018)
- **BNO085 IMU** — 9-axis IMU with onboard sensor fusion; game rotation vector (GRV, 0x08) for outer angle loop, calibrated gyroscope (0x02) for inner rate loop
- **OpenESC-20x20 rev3.1 4-in-1 ESC (AM32 2.22)** — the ESC the drone flies with; bidirectional DShot600 via PIO on GPIO 6-9, with per-motor eRPM replies (see [DR-017](decision/DR-017-bidirectional-dshot-four-motors.md)). Hardware facts and limits: [OPENESC_20X20.md](dependencies/DShot/specification/OPENESC_20X20.md)
- **4x BETAFPV LAVA 1104 7200KV motors** with Gemfan 2218 three-blade props — two per lever end
- **Adafruit Micro SD SPI Breakout** ([#4682](https://www.adafruit.com/product/4682)) — MicroSD for black box telemetry logging
- **Adafruit PCF8523 RTC Breakout** ([#5189](https://www.adafruit.com/product/5189)) — on the I2C bus, no longer used by a flight (the PC names each session)
- **Wingman** — the second Pico 2 from the [DShot](dependencies/DShot) test bench. In every run it records the AS5600 encoder (`bench/recorder/encoder_recorder.py`), timed from the flight Pico's start line on GPIO 15; on the DShot bench it also records every DShot frame and reply on the wire
- **Power Distribution Board** — Motor power supply

## Mechanical Setup

Carbon fiber drone frame (10 g) on a 3D-printed PETG subframe (8 g) forming a swinging lever pivoting around a central axis. Motor shaft separation: **6.5 cm**. Frame has 4 motor mounts, all in use: two motors per lever end (M1+M3 and M2+M4), driven as pairs. The motors produce **downward** thrust (inverted for safety — bench can't fly off the desk). Differential thrust creates torque to control lever angle. Mechanical range is approximately ±50°.

**Previous frame (retired 2026-04):** 125 g aluminum profile + PLA parts, 18.5 cm motor separation. ~7× heavier, ~3× longer arm.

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
- Sensor signs are set in `vehicle.sensor_orientation.imu_invert` in `vehicle.json` (covers roll and gyro, the same physical axis) and `encoder.invert` in `bench.json`. Control-law signs are set in `vehicle.signs`. There are no hardcoded negations.
- The preflight sweep checks the signs and the motor-to-end mapping from the encoder before every flight; after a reassembly it is run on its own (`bench/flight-runner/preflight.py`).

### Motor positions on the drone

Seen from above, with the Pico's USB end as the nose:

| Motor | GPIO | Position | Turns | ESC setting "direction reversed" |
|-------|------|-------------|-------------------|-----|
| M1    | 6    | rear left   | counter-clockwise | on  |
| M2    | 7    | front left  | clockwise         | off |
| M3    | 8    | rear right  | clockwise         | off |
| M4    | 9    | front right | counter-clockwise | on  |

The mix table (`vehicle.mixer.motors` in `vehicle.json`) follows from this. All four motors are wired to the ESC in the
same order, so the directions depend on the ESC setting: an ESC with default settings turns its motor clockwise.

### Pin assignments

Flight Pico:

| GPIO | Function |
|------|----------|
| 2, 3 | BNO085 reset, interrupt |
| 4, 5 | I2C bus 0 SDA, SCL: BNO085 (`0x4A`), on the PiCowbell Stemma QT pins |
| 6-9 | Motors 1-4 DShot (ESC channels 1-4) |
| 15 | Wingman start line: high from just before arming until the motors are stopped |
| 16-19 | SD card on SPI0: MISO, CS, SCK, MOSI |

The flight Pico from above, USB at the top. The numbers inside the board are physical pins; `GPn` is GPIO n, and a pin
with no function next to it is not assigned.

```text
                              ┌─────┐
                      ┌───────┤ USB ├───────┐
                 GP0  │  1    └─────┘   40  │ VBUS
                 GP1  │  2              39  │ VSYS  Buck converter +
                 GND  │  3              38  │ GND   Buck converter -
   BNO085 reset  GP2  │  4              37  │ 3V3_EN
BNO085 interrupt GP3  │  5              36  │ 3V3 OUT  BNO085 VIN, SD 3V
     BNO085 SDA  GP4  │  6              35  │ ADC_VREF
     BNO085 SCL  GP5  │  7              34  │ GP28
     BNO085 GND  GND  │  8              33  │ AGND
  Motor 1 DShot  GP6  │  9              32  │ GP27
  Motor 2 DShot  GP7  │ 10    Pico 2    31  │ GP26
  Motor 3 DShot  GP8  │ 11              30  │ RUN
  Motor 4 DShot  GP9  │ 12   (RP2350)   29  │ GP22
                 GND  │ 13              28  │ GND
                 GP10 │ 14              27  │ GP21
                 GP11 │ 15              26  │ GP20
                 GP12 │ 16              25  │ GP19  SD MOSI
                 GP13 │ 17              24  │ GP18  SD SCK
                 GND  │ 18              23  │ GND   SD GND
                 GP14 │ 19              22  │ GP17  SD CS
     Start line  GP15 │ 20    DEBUG     21  │ GP16  SD MISO
                      └─────────────────────┘
```

Power for the flight Pico comes from the battery through the ESC and a buck converter, into VSYS (pin 39, 1.8-5.5 V)
and GND (pin 38):

```text
┌─────────┐      ┌────────────────┐      ┌────────────────┐      ┌─────────────┐
│ Battery ├──────┤ OpenESC 4-in-1 ├──────┤ Buck converter ├──────┤ Flight Pico │
└─────────┘      │ ESC            │      └────────────────┘      └─────────────┘
                 └───────┬────────┘
                         │
                 ┌───────┴────────┐
                 │ Motors 1-4     │
                 └────────────────┘
```

Wingman (same GPIO number as the flight Pico on every shared line, and a shared ground):

| GPIO | Function |
|------|----------|
| 0, 1 | I2C bus 0 SDA, SCL: AS5600 (`0x36`) |
| 6-9 | ESC signal lines, recorded by the DShot bench's observer (not during a flight) |
| 15 | Start line from the flight Pico (input) |

The constants are in `flight_controller/src/board.py` (I2C, IMU), `flight_controller/src/flight.py` (SD), `flight_controller/src/motors.py` (motors),
`flight_controller/src/start_line.py` (GPIO 15) and `bench/flight-runner/scripts/record_encoder.py` (the wingman's encoder pins).

## Architecture

- **Control (`flight_controller/src/core/`, hardware-free, unit-tested on the PC).** The vehicle is the X-quad, as if it flew free; the bench is a rig that holds some of its axes still. `ControlCore` runs a cascaded PID in the body's axes:
  - The IMU's mounting (`vehicle.sensor_orientation.body_from_imu`) remaps the BNO085's rotation vector and gyroscope into the body's axes.
  - Roll and pitch angle loops run on the game rotation vector. A feedforward term predicts the current angle from the measured report lag plus a fixed actuator lag (DR-006).
  - Roll, pitch and yaw rate loops run on the calibrated gyroscope; yaw has no angle loop. Loop rates come from `vehicle.loops.{angle|rate}.frequency_hz` (DR-008, DR-010).
  - The X-quad mix table (`vehicle.mixer.motors`) turns the three outputs into four throttles.
- **Flight (`flight_controller/src/flight.py`).** The inner loop runs on IMU data delivery: no new gyro sample, no cycle. Fuses abort a run on IMU staleness and on a stale game rotation vector; their limits, and the motor start-up before the loop opens, are in `vehicle.json`. The flight controller has no encoder: it reads only `vehicle.json` and `flight_plan.json` (DR-018).
- **Motors (`flight_controller/src/motors.py`, DShot driver in `dependencies/DShot`).**
  - Four bidirectional DShot600 motors use PIO state-machine pairs (0,1), (2,3) in PIO0 and (4,5), (6,7) in PIO1.
  - The driver's `update()` runs on Core 1 every 1045 µs.
  - Arming takes at least 2 s and completes only when every ESC replies.
  - Throttle is 0 or 48-1000.
  - Every exit sends throttle 0 through the live loop before the signal ends (DR-017).
- **Telemetry (`flight_controller/src/telemetry/`, DR-002, DR-016).** Binary records (`core/record_format.py`, 168 bytes) go to a pre-allocated file on the SD card; time-gated GC keeps the loop's timing even. Each record ends with every motor's latest raw DShot reply, decoded to eRPM on the PC.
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

### Session folders and config

A run's SD folder `/sd/flights/<session>/` is named by the PC (`session_name.txt`) and holds:
- raw copies of the vehicle's own configuration files, `vehicle.json` and `flight_plan.json`;
- the telemetry log: `log.tmp` while the run is recording, `log.bin` after a clean close;
- `meta.txt` (outcome and device facts);
- `crash.log`, written only after a failure.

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

The configuration is three files, the vehicle's two in `flight_controller/config/` and the bench's in `bench/`, each the source of truth for its own keys and each copied raw, never re-serialised:
- `vehicle.json`: `loops` (per axis), `motor`, `startup`, `fuses`, `feedforward`, `sensor_orientation.body_from_imu`, `mixer`, `telemetry` (the flight log). Uploaded to the Pico and copied into the SD run folder; read by the flight controller. `telemetry.sink` is `sd` or `none` (no card wired: the flight program records nothing, and `check_config.py` refuses a bench run);
- `flight_plan.json`: `duration_s`, `setpoint`. Uploaded and copied the same way; read by the flight controller;
- `bench.json`: `start_angle_deg`, `encoder` (`axis_center`, `invert`, `sample_hz`), read by the PC and the wingman. Never uploaded to the flight Pico; the PC places it in the session folder at pull time.

`specification.json` (the acceptance thresholds) is in `bench/` too and is placed in the session folder the same way. `check_config.py` validates all three configuration files.

## Roadmap

### M1: Single-axis PID with encoder — DONE

Single PI(D) loop at 50 Hz using AS5600 encoder feedback. Differential thrust mixer for 2 motors. Lever holds at 0° within ±3°. See [DR-001](decision/DR-001-pid-lever-stabilization.md).

### M2: Switch to BNO085 IMU as primary control input — DONE

PID input switched from AS5600 encoder to BNO085 game rotation vector (gyro+accel, no magnetometer). Roll angle extracted from quaternion via single `atan2`. AS5600 encoder retained as telemetry-only ground truth. Telemetry stores encoder angle as a direct scalar (degrees) and raw IMU quaternion for offline analysis. See [DR-005](decision/DR-005-bno085-pid-input.md).

BNO085 sensor calibration (accel, gyro, magnetometer) and all-axes tare completed and saved to flash. Calibration + tare reduced MAE from 22 deg to 2.87 deg and eliminated limit cycle oscillation. See [BNO085 ADR-004](dependencies/BNO085/decision/004-sensor-calibration.md).

### M2a: Telemetry logging (black box) — DONE

Binary telemetry logging to SD card via SD card breakout. Each run creates a folder (`/sd/flights/<session>/`) containing the telemetry log (`log.tmp` or `log.bin`, decoded to `log.csv` on the PC), `vehicle.json` and `flight_plan.json` (raw copies of the deployed config — source of truth for analysis). `ticks_ms` provides precise row timing. See [DR-002](decision/DR-002-telemetry-logging.md).

Motor pins reassigned from GPIO 4/5 → 6/7 → 10/11 (freeing GPIO 4/5 for PCF8523 RTC, then RGB LED pins), and later to GPIO 6-9 for the four-motor ESC once the Display Pack was removed (DR-017).

### M3: Mixer abstraction — DONE

Extracted `base ± output` motor mapping into `LeverMixer` class (`mixer.py`). Makes code drone-topology-agnostic — swap a mix table to support different frame types (2-motor lever, quadcopter X-frame, etc.). Also reorganized telemetry into `telemetry/` package.

**Depends on:** M1 (pure code refactor, no hardware dependency).

### M4: Cascaded PID (angle loop + rate loop) — DONE

Two nested PID loops replacing the single angle PID. Outer angle loop (50 Hz) computes a desired rotation rate from GRV quaternion (game rotation vector, drift-free); inner rate loop (200 Hz) tracks that rate using calibrated gyroscope angular velocity. Initial sensor choice (GIRV) was replaced after hardware testing revealed ~1.5°/min gyro integration drift; see [DR-010](decision/DR-010-grv-calibrated-gyro-dual-report.md). Both loops run in a single main loop with iteration-counter gating.

Baseline result (2026-02-22, 77s run with active disturbance): **0.36° MAE**, 0.09 Hz oscillation frequency, zero windup events, Pearson r=0.999. 3× improvement over prior baseline (1.12° MAE, 2026-02-20) following BNO085 re-calibration, correct tare procedure, and AXIS_CENTER correction (422→411→406).

Post-baseline improvements (2026-02-22): precision 3D-printed jig established true AXIS_CENTER=406, lever mechanically balanced, `ki=0.05` with `iterm_limit=5` added to angle PID to compensate for residual imbalance and slow GRV drift. Result: **0.00 Hz oscillation**, symmetric motor output, lever holds true horizontal.

See [DR-008](decision/DR-008-cascaded-pid.md) and [DR-010](decision/DR-010-grv-calibrated-gyro-dual-report.md).

**Depends on:** M2 (IMU as input), M2a (telemetry to validate improvement), M3 (clean mixer).

### Mechanical rebuild: aluminum lever → carbon fiber drone frame — DONE (2026-04-03)

Replaced 125 g aluminum profile + PLA parts (18.5 cm arm) with a 10 g carbon fiber drone frame + 8 g PETG subframe (6.5 cm motor separation). ~7× mass reduction, ~3× shorter arm. Frame has 4 motor mounts; 2 installed at the time (all 4 in use since the move to the 4-in-1 ESC, DR-017).

First post-rebuild test run (2026-04-03): MAE=30.09°, Pearson r=−0.87 (inverted tracking). Root cause: IMU axis reorientation with new frame. AXIS_CENTER recalibrated to 275.

**Depends on:** hardware fabrication.

### Post-rebuild PID retuning — DONE (2026-04-07)

Full retuning required after mechanical rebuild invalidated all previous gains. Key finding: the controller must satisfy a **force budget** — `angle_kp × start_angle_error ≥ ANGLE_RATE_LIMIT` — or the outer loop never saturates the rate limit and produces insufficient differential thrust to lift from the restrictor. The frame is precisely balanced; the ~18 g of resistance at −59° is wire tension (cables routed outside the rotation axis, no slip ring) plus bearing friction — a roughly constant force, not gravity-dependent. Thrust slope: ~0.147 g/DShot unit at BASE=600.

Empirical thrust data (BetaFPV Lava 1104 7200KV, single motor):

| DShot value | Throttle % | Thrust |
|---|---|---|
| 200 | ~24% | 11 g |
| 500 | ~30% | 31 g |
| 600 | ~35% | 45 g |
| 800 | ~47% | 75 g |

Systematic tuning steps: angle_kp 1.0→3.5, angle_kd 0.1→0.3 (reduced oscillation 0.27→0.05 Hz), iterm_limit 30→100 (max I contribution 1.5→5 deg/s). BASE=500 tested and rejected — thrust curve asymmetry below BASE=600 reduces available differential from 19.5 g to 13.5 g.

**Baseline (run `2026-04-07_16-19-21`, 141.8s):**

| Metric | Value |
|---|---|
| Time to reach horizontal | 1.3 s |
| HoldMAE | 6.90° |
| Time at horizontal | 124.8 s |
| Oscillation freq | 0.05 Hz |
| Gains | angle kp=3.5 ki=0.05 kd=0.3 iterm_limit=100; rate kp=0.5 kd=0.003 |

Additional findings: IMU tare quality with precision jig + bubble level is ~0.10° residual — not the limiting factor. GRV dynamic lag (~0.8°) is the sensor floor independent of tare quality. Power supply limit (30W) requires LiHV batteries at BASE≥600; ~25s per charge.

See `decision/DR-008-cascaded-pid.md` Amendment 2026-04-07.

### Settling oscillation fix — DONE (2026-05-14)

A bimodal settling mode was present in ~1/3 of runs: the lever reached setpoint but then ring-down took 79–91s (goal: ≤60s hold). Root cause: the angle PID I-term accumulated 10–29 deg/s during the approach with `iterm_limit=100`; at setpoint crossing where P≈0, the residual drove overshoot ≥19%, triggering a slow ring-down. Fix: `angle_kd` 0.3→0.5, `angle_pid.iterm_limit` 100→5. Hold I-term equilibrium (1–3 deg/s) is well below 5, so hold quality is unaffected. Expo=0.3 was tested and rejected (worsened overshoot by removing P-term approach braking without touching the I-term).

**Confirmed baseline (3 consecutive flights, 2026-05-14):**

| Metric | Value |
|---|---|
| T_s (settling time) | 17–26 s |
| Overshoot | 11–14% |
| HoldMAE_s (post-settle) | 1.9–3.3° |
| Gains | angle kp=3.0 ki=0.05 kd=0.5 iterm_limit=5; rate kp=0.5 kd=0.009 |

See `decision/DR-008-cascaded-pid.md` Amendment 2026-05-14.

**Depends on:** mechanical rebuild, M4.

### Tolerance band ±9° — ABANDONED (2026-05-18 to 2026-05-30)

The goal was every KPI passing at a ±9° band.
- `angle_kp` 3.0→3.5 and `angle_ki` 0.05→0.10 produced three clean passes (T→SP 3.7–4.6 s, hold 101–117 s, HoldMAE 1.0–2.7°).
- Confirmation then failed nine times in a row. The wire harness (no slip ring) shifts the mechanical equilibrium at each reset, which changes the IMU-encoder bias. Runs passed only with that bias below −1.45°.
- `tolerance_deg` went back to 10. Measuring IMU against encoder across re-mounts ([IDEA-003](ideas/IDEA-003-fixed-frame-imu-noise-floor.md)) is the next step there.

A later `angle_kd` sweep (0.5→0.7, 2026-05-31) settled on 0.65.

### Bidirectional DShot, four motors, PC-orchestrated runs — IN PROGRESS (2026-11-15)

The bench moves to the [DShot](dependencies/DShot) test bench's power train: a KM55A2 4-in-1 ESC on AM32 2.22 driving four 1104 motors (two per lever end) with bidirectional DShot600. The drone itself flies with the OpenESC-20x20, on the same firmware version and motors.
- **Motors.** The driver's command loop runs on Core 1. Arming waits until every ESC replies. Every exit path stops the motors by sending throttle 0 before ending the signal.
- **Telemetry.** Each motor's raw reply is logged and decoded to eRPM on the PC.
- **Display Pack removed.** Runs are started and judged from the PC, as on the DShot bench:
  - the PC names the session and records it in `session.json`;
  - it validates the config before anything reaches the Pico;
  - it pulls the session and analyses it.

Code done; bench verification and retuning for the new motors are pending. The throttle settings of the old power train lie outside the vehicle's configured range and are refused until retuned. A spin fuse (abort on a motor that stops replying) is in the backlog ([IDEA-010](ideas/IDEA-010-motor-spin-fuse.md)). See [DR-017](decision/DR-017-bidirectional-dshot-four-motors.md).

**Depends on:** retuning throttle range and gains on the new power train.

### Bench and vehicle separation — IN PROGRESS (2026-12-04)

First step towards flying without the bench ([DR-018](decision/DR-018-bench-and-vehicle-separation.md)):
- The flight code moved to `flight_controller/` (`src/` for everything that flies, `tests/` for its tests), which will become its own repository. It reads only `vehicle.json` and
  `flight_plan.json`.
- The AS5600 moved to the wingman. It is recorded from the start line and merged into `log.csv` on the PC.
- The in-flight gyro/encoder sign fuse is replaced by a preflight sweep before every flight. Each motor pushes its end
  down, and the PC checks the motor mapping and the IMU against the encoder.

Code done. Pending: rewiring the encoder to the wingman, the first preflight on the bench, and a flight that compares
cycle timing with the last flight before the change. The next steps are in the backlog:
[IDEA-011](ideas/IDEA-011-vehicle-independent-of-the-pc.md) (arming, failsafe, flight log and control input on board)
and [IDEA-012](ideas/IDEA-012-three-axis-free-flight.md) (three axes, X-quad mixer, upward thrust, hover throttle).

### M5: Multi-axis control

Add roll and/or yaw axes. Requires either mechanical modifications to the bench or moving to an actual drone frame.

Flight controller done in code (2026-12-20), not flown: the vehicle is the X-quad only
(`flight_controller/src/core/control.py`), with roll and pitch angle loops over roll, pitch and yaw rate loops, the
IMU's mounting and the mix table from `vehicle.json`, and per-axis telemetry. It is tested against a three-axis
simulation. The bench pipelines (preflight sweep, pull, analysis, config check) still expect the lever and have not
followed (DR-019, amendment of 2026-12-20).

**Depends on:** M3 (mixer), M4 (cascaded PID), mechanical rebuild.

## Known Issues / Backlog

### BNO085 intermittent I2C EIO crash

Rare `OSError: [Errno 5] EIO` on `imu.update_sensors()` during a run. First captured 2026-02-23 (`ticks_ms=163752`, ~2 min 44 s into run). Likely cause: BNO085 internal firmware assert or watchdog reset leaving the I2C bus in an inconsistent state. The traceback is written to `crash.log` in the run's SD session folder, and the run's outcome line names the error. Needs dedicated uptime / stability test runs to reproduce reliably before a fix is designed.

### ~~Rate PID D-term: switch to measurement derivative before enabling~~ — FIXED

`PID.compute` now accepts an optional `measurement` parameter. When provided, D is computed
from `−d(measurement)/dt` instead of `d(error)/dt`, avoiding derivative kick when the setpoint
steps. The inner rate loop passes `measurement=gyro_x`. The outer angle loop is unaffected
(setpoint is a constant 0°, so error derivative already equals measurement derivative).

### ~~Thrust linearization / expo~~ — CLOSED (rejected 2026-05-14)

Expo was tested twice (2026-04-10 at expo=0.1; 2026-05-02 and 2026-05-14 at expo=0.3). Both attempts worsened hold quality. The root cause: expo reduces P-term authority near setpoint (approach braking) without affecting the I-term. When the slow-settle mode was I-term driven (the actual root cause identified 2026-05-14), expo removed the one mechanism that could slow the lever before crossing — net effect was more overshoot, not less. See `decision/DR-012-thrust-expo.md`.

Actuator nonlinearity compensation (per-motor thrust curve inversion) remains a valid future item once DR-007 thrust measurements exist, but is separate from gain scheduling.

### ~~I-term relax for large disturbances~~ — CLOSED (solved differently, 2026-05-14)

The symptom this item described — post-disturbance overshoot from I-term accumulation — was the root cause of the bimodal slow-settle mode. Resolved by reducing `iterm_limit` from 100 to 5, which caps approach-phase accumulation at ≤5 deg/s without freezing integration. Hold I-term equilibrium (1–3 deg/s) is well within the new limit. No code change required.

### ~~Telemetry not flushed on crash~~ — FIXED

`flight.py` closes the SD session in its `finally` block on every exit path, after stopping the motors; each cleanup step is guarded on its own, so one that fails does not skip the rest. A crash leaves `crash.log` and `meta.txt` (with the outcome) in the session folder.

## Test Bench vs Real Drone

See [DR-001, "Test Bench vs Real Drone" section](decision/DR-001-pid-lever-stabilization.md) for a detailed comparison covering: single axis vs three axes, single PID vs cascaded PIDs, encoder vs IMU, and fixed pivot vs free flight.

## Project Structure

```
├── flight_controller/       # The vehicle (future own repository)
│   ├── config/
│   │   ├── vehicle.json     # Vehicle configuration (loops, motor, IMU mounting, mixer, telemetry)
│   │   └── flight_plan.json # Flight plan (duration, setpoint)
│   ├── src/                 # Everything that flies on the drone, deployed to the flight Pico
│   │   ├── flight.py        # Entry point, run from the PC: control loop, fuses, outcome report
│   │   ├── motors.py        # Four bidirectional DShot motors: build, arm, stop
│   │   ├── core1_runner.py  # The DShot command loop on Core 1
│   │   ├── start_line.py    # The start line output
│   │   ├── board.py         # IMU wiring: I2C bus, pins, address
│   │   ├── imu.py           # IMU bring-up (GRV + calibrated gyro)
│   │   ├── imu_axes_check.py # Raw three-axis IMU readout for checking the mounting (/imu-axes)
│   │   ├── core/            # Hardware-free control logic (unit-tested on the PC)
│   │   │   ├── control.py   # ControlCore: three-axis cascaded PID, feedforward, config checks
│   │   │   ├── attitude.py  # Quaternion to roll, pitch, yaw; the IMU's mounting
│   │   │   ├── fuses.py     # Staleness fuses
│   │   │   ├── startup.py   # Motor start-up between arming and the control loop
│   │   │   ├── pid.py       # PID controller with anti-windup and term introspection
│   │   │   ├── mixer.py     # X-quad mixer and its mix table
│   │   │   └── record_format.py # The telemetry record, shared with the PC decoder
│   │   └── telemetry/
│   │       ├── recorder.py  # TelemetryRecorder, SdSink, BlackholeSink (telemetry.sink "none")
│   │       └── sdcard.py    # SD card SPI driver (micropython-lib, with stop bit fix)
│   ├── pc/                  # What the PC imports: log.bin decoder, ControlCore, config checks (never deployed)
│   ├── tools/               # Load and start the vehicle, no bench needed: deploy, pico_run, motor_check
│   └── tests/               # Every test of the vehicle: control, PID, mixer, closed-loop simulation
├── bench/                   # The test bench around the vehicle
│   ├── bench.json           # Bench configuration (start angle, encoder)
│   ├── specification.json   # KPI acceptance thresholds
│   ├── recorder/            # encoder_recorder.py: runs on the wingman, records the AS5600
│   ├── flight-runner/       # run.py: one flight end to end; preflight.py: the sweep on its own;
│   │                        #   scripts/: check_config, preflight_sweep/_check, record_encoder,
│   │                        #   encoder_stream, pull_flights, vehicle_path
│   └── flight-analyser/     # run.py: gate -> plots -> verdict -> diagnose -> report
├── dependencies/            # Git submodules: AS5600, BNO085, DShot (driver + DShot test bench), PCF8523
├── tests/                   # PC tests of the pipelines and their contract with the Pico (pytest)
├── tools/                   # Pico utilities: tare.py (IMU tare), clear_sd.py
├── test_runs/flights/       # One folder per run: session.json, run.log, vehicle/flight_plan/bench/specification json, log.csv, analysis/
├── ideas/                   # IDEA-NNN improvement proposals
├── decision/                # Decision Records (DR-001 to DR-019)
└── specification/           # Datasheets and reference material
```

## Deployment and Running

Clone with submodules:
```bash
git clone --recurse-submodules <repo-url>
```

- **Deploy:** `python flight_controller/tools/deploy.py --full` checks the configuration, uploads the source, the drivers and `vehicle.json` + `flight_plan.json` to the Pico, then hard-resets it. Without `--full` it uploads those two files only. The file list lives in `deploy.py`.
- **Fly the drone without the bench:** `python flight_controller/tools/pico_run.py flight_controller/src/flight.py`, after a deploy. It needs neither the wingman nor the encoder. Ctrl-C on the PC is not a reliable stop: cut the ESC's power.
- **Run a bench flight:** `python bench/flight-runner/run.py`. It names the session, validates the config, checks the wingman, deploys the config, runs the preflight sweep, runs the flight with the encoder recorded, pulls the telemetry, merges the encoder and analyses it. Its result is one JSON line.
- **Preflight on its own** (after a reassembly): `python bench/flight-runner/preflight.py`.
- **Check the motors:** `python flight_controller/tools/pico_run.py flight_controller/tools/motor_check.py`. It spins each motor alone and reports its eRPM.
- **Check the IMU axes** (after mounting on a frame; needs a `--full` deploy first): `/imu-axes`, or `python flight_controller/tools/pico_run.py flight_controller/src/imu_axes_check.py`. It prints raw roll, pitch, yaw and gyro x, y, z for 90 s; no motors.
- **Record the encoder by hand:** `python bench/flight-runner/scripts/record_encoder.py --out <file> --max-record-s <s>` waits on the wingman for the start line.

## License

See individual submodule repositories for their licenses.
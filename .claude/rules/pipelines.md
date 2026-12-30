---
paths:
  - "bench/flight-runner/**"
  - "bench/flight-analyser/**"
  - "tests/**"
---

# Rules of the PC pipelines

## Running a flight (`bench/flight-runner/`)

The DShot test bench (`dependencies/DShot`, its `scripts/run_session.py`) is the reference for how a run is done.

- **The Pico reports facts, the PC judges.** The Pico's console summary and `meta.txt` are facts. The verdict is the
  PC's. (DR-017)
- **The session folder and `session.json` are created first**, before tests, validation or deploy, so every later failure
  is recorded with its session (`start_failure`, `pull_failure`).
- **The configuration (`vehicle.json`, `flight_plan.json`, `bench.json`) is validated on the PC before anything is loaded into the Pico.** The checks are the Pico's own pure
  functions, imported through the vehicle's `pc` package. The driver's limits are read from its source, never copied.
- **Every script that arms the motors runs in a fresh interpreter**: hard reset first (`deploy.hard_reset()`,
  `pico_run.py`). In a reused interpreter every bidirectional DShot capture reads zero and arming never completes.
- **The encoder is the wingman's** (DR-018). No run starts without the wingman connected; a preflight sweep that fails
  stops the run before any closed-loop flight; a flight whose encoder recording is incomplete or does not cover every
  logged row is not analysed (stage `record`). The PC places the recording on the flight's time axis from the flight
  Pico's `line_high_ticks_ms` fact.
- **`run.py`'s stdout is one JSON line**: the result for the calling skill. All progress goes to stderr.
- Every failure is reported, with its stage. A step that fails quietly (exit 0, nothing pulled) is a bug.

## Analysing a flight (`bench/flight-analyser/`)

- **Stage order is sequencing only, never a data dependency.** Each stage reads `log.csv` and the config through the shared
  loaders (`flight_data_loader.py`, `configuration_loader.py`, which reads the three configuration files of the run folder). A quantity two stages need belongs in a loader. No stage
  reads another stage's output file.
- **Forensic before judging.** Plots render unconditionally, before any stage that can fail the run, so a hard fail still
  leaves its visual record.
- **The gate detects symptoms; the invariants detect root causes.** The gate asks whether a run is structurally valid
  to analyse (files, truncation, start position, power). The invariants check the sign and orientation contracts.
- Older runs stay loadable: a column added to the telemetry is optional in the loader.

## Tests (`tests/`)

- PC only, plain pytest. These tests cover the pipelines and the contract between them and the Pico (the record format,
  the config checks, the decoder, the encoder merge, the preflight check). The flight controller's own tests are in
  `flight_controller/tests/`; both folders run with a plain `python -m pytest`. Nothing imports `machine`.

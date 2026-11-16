---
paths:
  - "pipelines/**"
  - "tests/**"
---

# Rules of the PC pipelines

## Running a flight (`pipelines/flight-runner/`)

The DShot test bench (`dependencies/DShot`, its `scripts/run_session.py`) is the reference for how a run is done.

- **The Pico reports facts, the PC judges.** The Pico's console summary and `meta.txt` are facts. The verdict is the
  PC's. (DR-017)
- **The session folder and `session.json` are created first**, before tests, validation or deploy, so every later failure
  is recorded with its session (`start_failure`, `pull_failure`).
- **The config is validated on the PC before anything is loaded into the Pico.** The checks are the Pico's own pure
  functions from `src/core/control.py`. The driver's limits are read from its source, never copied.
- **Every script that arms the motors runs in a fresh interpreter**: hard reset first (`deploy.hard_reset()`,
  `pico_run.py`). In a reused interpreter every bidirectional DShot capture reads zero and arming never completes.
- **`run.py`'s stdout is one JSON line**: the result for the calling skill. All progress goes to stderr.
- Every failure is reported, with its stage. A step that fails quietly (exit 0, nothing pulled) is a bug.

## Analysing a flight (`pipelines/flight-analyser/`)

- **Stage order is sequencing only, never a data dependency.** Each stage reads `log.csv` and the config through the shared
  loaders (`flight_data_loader.py`, `configuration_loader.py`). A quantity two stages need belongs in a loader. No stage
  reads another stage's output file.
- **Forensic before judging.** Plots render unconditionally, before any stage that can fail the run, so a hard fail still
  leaves its visual record.
- **The gate detects symptoms; the invariants detect root causes.** The gate asks whether a run is structurally valid
  to analyse (files, truncation, start position, power). The invariants check the sign and orientation contracts.
- Older runs stay loadable: a column added to the telemetry is optional in the loader.

## Tests (`tests/`)

- PC only, plain pytest; `src/` is on the path, so `core/` is tested directly. Nothing imports `machine`. Pico-only modules
  are checked through what they produce: the record format, the config checks, the decoder.

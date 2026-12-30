# CLAUDE.md

This file provides guidance to Claude Code (claude.ai/code) when working with code in this repository.

## Project Overview

Test bench for learning flight control on a Raspberry Pi Pico 2: a single-axis lever with two motors at each end,
stabilised by a cascaded PID on BNO085 IMU input, with an AS5600 encoder at the pivot as ground truth. Runs are
started, recorded and judged from the PC.

This file holds conventions and pointers, not facts about the setup. Where everything else is:

- **The bench, the code and how a run works** (hardware, wiring, pins, sign convention, architecture, project
  structure, session folders, config layout, deploying and running): `README.md`.
- **Goals and their status:** `README.md`, "Roadmap". **Open problems and proposals:** `ideas/` (IDEA-NNN).
- **Why things are the way they are:** `decision/` (DR-NNN).
- **Flight data:** `test_runs/flights/`.

## Development Environment

- **Pico code** (`flight_controller/src/`, `bench/recorder/`, `tools/`, the Pico-side scripts in `bench/flight-runner/scripts/`):
  MicroPython on the RP2350. `flight_controller/` is the vehicle, on its way to its own repository: `src/` is everything
  that flies on the drone, `config/` its configuration, `tools/` loads and starts it, and `tests/` is every test of it. Nothing in `src/`
  reads the encoder or `bench.json`; its only bench hook is the start line output (DR-018).
- **PC code** (`bench/flight-runner/`, `bench/flight-analyser/`, `tests/`): CPython. Tests: `python -m pytest` (the pipelines' `tests/` and the vehicle's
  `flight_controller/tests/`).
- The flight Pico is on **COM7**; everything reaches it through `mpremote`. The wingman (second Pico, the encoder recorder)
  is found by its unique ID, never by COM number (`wingman_board.py` in the DShot bench).
- Dependencies are git submodules under `dependencies/`. Each has its own CLAUDE.md, and its conventions apply when
  working inside it.

## Hardware permissions

- **Ask the owner to set up the bench before anything runs on either Pico**: deploy, motor check, preflight, encoder
  recording, flight.
  Present the steps as a checklist and wait for the go; never trigger a run on your own.
- PC-only work needs no permission: tests, `check_config.py`, analysis of pulled runs.
- After an edit of `vehicle.json` or `flight_plan.json`, deploy explicitly (and confirm the upload count) before running a flight, even though
  `run.py` deploys too.
- After any mechanical reassembly, the encoder and IMU signs and the motor-to-lever-end mapping are checked empirically
  before a closed-loop flight (the preflight skill; `sensor_orientation` in `vehicle.json` and `encoder.invert` in `bench.json`).

## Ways of working

- Work on a feature branch, not on master.
- Commit only when the owner asks. A push or a merge to master needs the owner's go.
- Temporary files go under `tmp/` in the project root.

## Analysing flight results

- Run the analysis pipeline (`bench/flight-analyser/run.py`); the plots come first, and the owner reads them first.
- **Trust telemetry over perception** when the two disagree.
- **No unrequested physical explanations.** Do not suggest mechanical causes (loose parts, frame state), power causes
  or IMU-state causes (tare, calibration drift) unless the owner raises them. Report what the telemetry shows; state
  run-to-run variance at identical config as variance, without a list of possible causes.
- The bench runs on a DC power supply, never batteries.
- Machine-generated files (JSON, CSV) may be parsed by scripts. Markdown written by people or by Claude (reports,
  decision records) is read with the Read tool, never with a regex parser.

## Where documents live

- **`README.md`** describes the bench and the project as they are now, and the roadmap.
- **`decision/`** holds decision records: see `.claude/rules/decision-records.md`.
- **`ideas/`** is the backlog: one IDEA-NNN file per open problem or proposal.
- **`specification/`** holds datasheets and external reference material, nothing about our own setup.
- **This file** holds conventions only. Status, results, plans and setup facts do not go here.

## Folder rules

Path-scoped rule files, loaded when a matching file is read or edited:

- **Pico code** (`flight_controller/src/`, `bench/recorder/`, `tools/`, Pico-side runner scripts): `.claude/rules/pico-code-style.md`.
- **Flight code** (`flight_controller/`, source and tests): `.claude/rules/flight-code.md` (motor safety, the control loop's budget, config, signs).
- **PC pipelines and tests** (`bench/flight-runner/`, `bench/flight-analyser/`, `tests/`): `.claude/rules/pipelines.md` (who judges, run flow, analysis
  stage order).
- **Decision records and ideas** (`decision/`, `ideas/`): `.claude/rules/decision-records.md`.

## Code and Documentation Style

**Documentation must stand alone.** A reader has only the source file — not the review meeting, not the session log,
not the ticket tracker. Never anchor documentation to external tracking artifacts: review finding IDs (F1, QA-F2),
ticket numbers, issue IDs, or session dates carry zero information outside the event where they were created and rot
immediately.

Write the constraint, invariant, or expected behavior directly. The artifact ID belongs in the commit message or
review notes — not the source file.

| Don't | Do |
|-------|----|
| `"""F1: feedforward must improve on raw GRV."""` | `"""feedforward must improve on raw GRV."""` |
| `# float division — QA-F2` | `# float division` |
| `def test_f7_invariant()` | `def test_motor_range_fits_config()` |
| `def _i10(fd, lead_ms, ff_sign)` | `def _check_feedforward_direction(fd, lead_ms, ff_sign)` |

This applies to all identifiers, not just docstrings. A name like `_i10` is an opaque serial number;
`_check_feedforward_direction` tells you what the function does without any external reference.

State facts and reasoning without attribution: no "community review" or "forum feedback". The argument stands on its own.

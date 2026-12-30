# CLAUDE.md

This file provides guidance to Claude Code (claude.ai/code) when working with code in this repository.

## Project Overview

A drone's flight controller on a Raspberry Pi Pico 2, and the test bench it was developed on. Every file belongs to one of
the two:

- **`flight_controller/`: the drone.** Everything that flies (a three-axis X-quad), its configuration, tools, tests and
  documents. It never reads or imports anything of the bench. It is on its way to its own repository.
- **`bench/`: the test bench.** The single-axis lever, the encoder and its recorder, the PC programs that run and judge a
  flight, its tests, documents and flight data. It uses the flight controller through `flight_controller/pc/` and
  `flight_controller/tools/deploy.py` only.

A new file goes into the folder of its owner, not into the root. The root holds only what covers both: this file, the
overview `README.md`, `dependencies/` and the Claude Code commands.

This file holds conventions and pointers, not facts about the setup. Where everything else is, in each of the two folders:

- **Hardware, wiring, how to use it, status:** `README.md`. **Contract and architecture:** `SPEC.md`.
- **Why things are the way they are:** `decision/` (DR-NNN). **Open problems and proposals:** `ideas/` (IDEA-NNN).
- **Flight data:** `bench/test_runs/flights/`.

## Development Environment

- **Pico code** (`flight_controller/src/`, `bench/recorder/`, the Pico-side scripts in `flight_controller/tools/` and
  `bench/flight-runner/scripts/`): MicroPython on the RP2350. Nothing in `flight_controller/src/` reads the encoder or
  `bench.json`; its only bench hook is the start line output (DR-018).
- **PC code** (`flight_controller/pc/`, `flight_controller/tools/`, `bench/flight-runner/`, `bench/flight-analyser/`): CPython.
  Tests: `python -m pytest` runs both suites, `flight_controller/tests/` and `bench/tests/`.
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

In the folder of the part they are about, `flight_controller/` or `bench/`:

- **`README.md`** describes that part as it is now, and its status. The root one is only an overview.
- **`decision/`** holds decision records, **`ideas/`** the backlog, one file per open problem or proposal. The numbers are
  shared by both parts: see `.claude/rules/decision-records.md`.
- **`specification/`** holds datasheets and external reference material, nothing about our own setup.
- **This file** holds conventions only. Status, results, plans and setup facts do not go here.

## Folder rules

Path-scoped rule files, loaded when a matching file is read or edited:

- **Flight controller** (`flight_controller/.claude/rules/`): `flight-code.md` (motor safety, the control loop's budget,
  config, signs) and `pico-code-style.md`.
- **Bench** (`bench/.claude/rules/`): `pipelines.md` (who judges, run flow, analysis stage order) and `pico-code-style.md`.
- **Decision records and ideas** of both: `.claude/rules/decision-records.md`.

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

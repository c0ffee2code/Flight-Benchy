# CLAUDE.md

Guidance for work inside the vehicle repository. Conventions and pointers only; facts about the vehicle are in
`SPEC.md`.

## What this is

The vehicle: a hardware-free control core, the flight program for a Raspberry Pi Pico 2 (RP2350, MicroPython), and their
tests. The vehicle is the three-axis X-quad, as if it flew free; a test rig may hold some of its axes still, and the
vehicle does not know which. Today the bench lives in the same repository; once extracted, it will consume this one as a git submodule.

## Hard boundaries

- No encoder, no bench configuration, no acceptance specification: nothing here reads or names them.
- No imports from outside this folder, and no root-level file on the test path.
- The vehicle copies only its own configuration files into a run folder.
- The public surface (`SPEC.md`, section 6) changes together with what pairs with it: the record format
  (`src/core/record_format.py`), the recorder's packing call and the round-trip test change in the same commit. The
  project is pre-alpha: no versioning, changelog or backward compatibility.
- Nothing runs on hardware without the owner setting the hardware up first and giving the go: deploy, motor check, arming,
  flight.

## Where things are

- **`SPEC.md`**: the specification, including the public surface and the open questions.
- **`.claude/rules/flight-code.md`**: the rules the flight code keeps (motor safety, loop budget, configuration, signs).
- **`.claude/rules/pico-code-style.md`**: naming and style of the MicroPython code.
- **`.claude/agents/`**: `vehicle-reviewer` and `vehicle-test-runner`, available to a session started in this folder.
- `src/` is everything that flies; `tests/` is every test of it; `pc/` is what a PC-side consumer imports.

## Tests

`python -m pytest` from this folder. It must pass with nothing outside the folder on the path. Plain pytest, PC only;
nothing imports `machine`.

Deployment is not self-contained yet: the flight Pico is loaded with the drivers in the root `dependencies/` folder
and the deploy list in the bench's `pipelines/flight-runner/scripts/deploy.py` (`SPEC.md`, section 7). Do not add
a driver or a deploy entry here without that section being updated.

## Style

- MicroPython: plain names, no `_` prefix, named constants, imports at the top, ASCII in console text. See the style rule.
- Documentation stands alone: no review IDs, ticket numbers or session dates in source or documents; state the
  constraint directly.
- Work on a feature branch. Commit only when asked.
- Temporary files go under `tmp/` in the repository root.

# CLAUDE.md

Guidance for work inside the vehicle repository. Conventions and pointers only; facts about the vehicle are in
`SPEC.md` and `README.md`.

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

- **`README.md`**: the hardware (parts, motor positions, pins, power), how to load and fly it, what comes next.
- **`SPEC.md`**: the specification, including the public surface and the open questions.
- **`.claude/rules/flight-code.md`**: the rules the flight code keeps (motor safety, loop budget, configuration, signs).
- **`.claude/rules/pico-code-style.md`**: naming and style of the MicroPython code.
- **`.claude/agents/`**: `vehicle-reviewer` and `vehicle-test-runner`, available to a session started in this folder.
- **`decision/`, `ideas/`, `reviews/`, `specification/`**: why things are as they are (DR-NNN), the backlog (IDEA-NNN), code
  reviews, external reference material. The numbers are shared with the bench's records.
- `src/` is everything that flies; `config/` is its configuration; `tests/` is every test of it; `pc/` is what a PC-side
  consumer imports; `tools/` loads it onto the Pico and starts it.

## Tests

`python -m pytest` from this folder. It must pass with nothing outside the folder on the path. Plain pytest, PC only;
nothing imports `machine`.

`tools/deploy.py` uploads the code, the configuration and the drivers. The drivers come from the `dependencies/` folder next
to this one (`SPEC.md`, section 7). A new module in `src/` goes on its list; a new driver also goes into that section.

## Style

- MicroPython: plain names, no `_` prefix, named constants, imports at the top, ASCII in console text. See the style rule.
- Documentation stands alone: no review IDs, ticket numbers or session dates in source or documents; state the
  constraint directly.
- Work on a feature branch. Commit only when asked.
- Temporary files go under `tmp/` in the repository root.

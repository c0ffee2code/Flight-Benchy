# DR-019: Vehicle Repository Boundary

**Status:** Proposed
**Relates to:** DR-016 (deterministic telemetry I/O), DR-017 (PC-orchestrated runs, start line), DR-018 (bench and vehicle separation), IDEA-011, IDEA-012

## Problem

DR-018 separated the flight controller from the bench in behaviour and in folders. It did not separate them in
ownership, and the flight controller is meant to become its own repository, consumed by the bench as a submodule. Several
things still tie the two together:

- One configuration file holds the vehicle's parameters, the command for a run, and the bench's settings. The vehicle
  copies it, with the acceptance specification, into every run folder. Neither file is the vehicle's alone.
- The PC reads the vehicle's output by mirroring it: the telemetry record format is written twice, once in the vehicle's
  recorder and once in the PC's puller, and a test keeps them equal. The PC's validation and preflight import the
  vehicle's source files by putting its folder on the import path.
- The vehicle's tests read the bench's configuration from the project root, so they cannot run on their own.
- The vehicle's drivers (IMU, DShot, clock) are submodules of the bench, and the bench's deploy step holds the list of
  files the Pico needs.

A repository of the vehicle's own cannot be extracted while any of these holds, and a consumer that mirrors the
vehicle's source breaks silently whenever the vehicle changes.

## Decision

### 1. The vehicle owns its contract, and ships what a consumer needs to use it

The vehicle's contract is written in one specification inside the vehicle's folder. It lists the public surface: the
telemetry record format, the signs helpers, the configuration schemas and validators, the start line, the `Outcome:` line
and `meta.txt`, and the run folder's files. Each item carries the rule for changing it, and the vehicle carries one
version number that rises on a breaking change.

The vehicle ships a PC-side module with what a consumer would otherwise copy: the decoder for its telemetry, the
conversions from raw IMU values to angle and rate, and the configuration validators. The bench imports that module and
mirrors nothing. The consistency test of the record format then belongs to the vehicle, as a round trip between its
recorder's layout and its own decoder.

### 2. The configuration splits along ownership

- The vehicle owns two files and their schemas: the vehicle's own parameters, and the flight plan, which is the command
  the vehicle accepts (setpoint, duration, profile). The bench writes an instance of each.
- The bench owns its own settings file (start angle, encoder) and the acceptance specification. The vehicle never reads
  or copies them. The PC places them in the run folder when it pulls the session.
- The vehicle copies only its own two files into the run folder, raw. The rule that a configuration is copied raw
  stays, now per file.
- Runs recorded before the split are discarded and regenerated, so no loader supports the single-file form.

### 3. The vehicle owns its drivers and its deploy list

The IMU, DShot and clock drivers become the vehicle's dependencies, and a manifest in the vehicle's folder lists every
file that goes to the Pico. The bench's deploy step reads the manifest. The encoder driver stays with the bench, as the
vehicle does not know the encoder.

### 4. The vehicle is self-contained

The vehicle's tests pass with nothing outside its folder on the path, using a configuration of their own. A test that
needs the bench belongs to the bench.

### 5. Extraction preserves history

The vehicle's folder is extracted by a history-rewriting filter that is given both the current paths and the paths from
before the move in DR-018, so the history of the flight code survives the rename. A split of a single path is not used,
because it follows one name and loses what was renamed into it.

### 6. Direction

The vehicle's target is a three-axis quad (IDEA-012) with failsafes and arming on board (IDEA-011). The single-axis lever
remains a supported vehicle profile for regression and tuning. This record fixes the boundary only; it builds neither.

## Alternatives Considered

- **Keep one configuration file.** Rejected. The file would still mix three owners, the vehicle would still copy a
  specification it does not use, and a schema change in one section would force a change to the shared file in the
  consumer's repository.
- **The vehicle ships a schema only, and each consumer writes its own decoder and validators.** Rejected. A schema says
  what a field is called, not what the controller does with it: the sign conventions and the preflight's use of the
  controller's own conversion depend on the code, and two implementations drift.
- **A copy of the vehicle's folder in the bench (a subtree copy).** Rejected. The bench's edits and the vehicle's would
  mix in one history, and the version a flight ran with would not be a single identifiable commit.
- **The bench stays the parent and the vehicle remains a folder.** Rejected. The vehicle's later work (the quad, the
  failsafes) is judged on other benches and on real flights; its history, issues and releases should not live inside one
  bench's repository.

## Consequences

### Positive

- A flight's code is one identifiable commit of one repository.
- The bench cannot drift from the vehicle's record format, signs or validators, because it uses the vehicle's own code.
- The vehicle's tests run anywhere, and a second bench can consume the same vehicle.
- The vehicle no longer carries the acceptance specification or the bench's settings in its runs.

### Negative / Trade-offs

- A change to the telemetry format or the schemas now needs a version bump and a deliberate update of the bench's
  submodule pointer.
- The configuration split touches the loader, the gate, the encoder merge, the puller, the config check, the deploy list,
  and the runner in one step, with no compatibility path for the old form.
- The PC module adds a second kind of file to the vehicle's repository, one that does not run on the Pico.
- Some open points are carried into the specification rather than settled here (how a profile is selected, how the
  control core takes two configuration files, where the format version is recorded).

## Verification

- The vehicle's tests pass from inside its folder with nothing else on the path.
- A flight recorded on the new layout loads and analyses end to end.
- A new run's folder holds the vehicle's two files and the bench's two files, each byte for byte as written, and the
  vehicle's SD folder holds only its own.
- The bench holds no copy of the record layout, and no import path points into the vehicle's source other than its PC
  module.
- A dry run of the extraction in a scratch clone keeps the history of the flight code across the move in DR-018, and the
  tests pass in the result.

## Implementation state

Done in the repository: the vehicle's two configuration files and their schemas (sections 2 and 5); the run folder
holding only the vehicle's own files; the PC module under `flight_controller/pc/`, which the bench imports; the record
format defined once, with its round-trip test inside the vehicle's tests; and the vehicle's tests passing from inside
its folder.

Deferred, with the drivers (section 3): the IMU, DShot and clock drivers are still git submodules in the repository's
root `dependencies/` folder, shared with the bench, and the list of files to deploy is still the bench's
`pipelines/flight-runner/scripts/deploy.py`. No manifest exists in the vehicle's folder. The vehicle's tests do not use
these drivers, so they pass without them. Nothing under `flight_controller/` has moved to own them.

Extraction still needs: the drivers moved in as the vehicle's submodules, the deploy list moved with them, and the
bench's submodule entries for those drivers removed once the bench consumes the vehicle.

## Amendment — 2026-12-20: no versioning in pre-alpha

The project is pre-alpha. The version number and changelog of section 1 are dropped, and so is the version bump named
under "Negative / Trade-offs": the public surface may change at any time, with no compatibility path. What stays is
that each item changes together with its paired pieces in one commit (the record format with the recorder and the
decoder's round-trip test, a schema with its validators). `SPEC.md` section 6 says what pairs with each item.

## Amendment — 2026-12-20: the vehicle is the multi-axis drone

Section 6 kept the single-axis lever as a supported vehicle profile. It is not: the vehicle is the three-axis X-quad,
and it behaves as if it flew free. A test rig may free one, two or three degrees of freedom; that is the rig's
constraint on the vehicle's motion, not a mode of the vehicle, and the vehicle does not know which axes the rig holds.
There is no profile key and no lever controller; the lever's sign settings (`signs`, `imu_invert`) are replaced by the
IMU's mounting and the X-quad mix table in `vehicle.json`. The rig makes a held axis sit at its setpoint, or accepts
that its loop saturates.

## Amendment — 2026-12-30: the vehicle deploys itself, the drivers stay shared

Section 3 gave the vehicle both its drivers and its deploy list. Only the list moves: the vehicle has its own deploy
tool, which knows every file the flight Pico needs, and its own tools to start a script and check the motors. The
drivers stay in the root `dependencies/`, shared by the vehicle and the bench, and the folder that holds the vehicle
provides them. The list is part of the tool, not a separate manifest, because nothing else reads it.

The motivation is that the vehicle is now flown without the bench: held by hand, or in a harness that lets it almost
fly. Such a run needs neither the wingman nor the encoder, and must not depend on the bench's runner.

Two consequences for ownership:

- The Core 1 command loop and the start line came from the DShot repository's test bench. They are the vehicle's own now:
  which core runs the loop is the application's choice, and the start line is part of the vehicle's public surface.
- Section 2 let the bench write the vehicle's two configuration files. They describe the drone (its motors, the IMU's
  mounting, its gains) and the command it flies, so they live in the vehicle's folder, and the bench's own two files in
  the bench's. The deploy tool refuses a configuration the flight program would refuse, before it uploads anything.

Every other file of the project follows the same rule: tests, tools, decision records, ideas, reviews, reference material
and flight data are in the folder of the part they are about, and the root keeps only what covers both. The numbering of
records and ideas stays common, so a reference such as DR-017 means one record wherever it is.

Still open: whether the vehicle's repository pins the driver versions it was tested with.

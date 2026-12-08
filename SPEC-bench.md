# Bench specification: what the bench expects from the vehicle

The bench is the PC-side and wingman-side equipment around the vehicle (`flight_controller/`, its own repository once
extracted). The vehicle's own contract is `flight_controller/SPEC.md`; this file is that contract seen from the
consumer, plus what the bench keeps for itself.

## What the bench expects from the vehicle

- **Telemetry decoding** through the vehicle's PC module (`flight_controller/pc/`): the decoder for `log.bin`. The bench
  keeps no copy of the record layout; `pull_flights` imports the decoder and writes the CSV. The decoder returns the
  DShot captures raw; for now `pull_flights` converts them to eRPM with the DShot driver under the bench's
  `dependencies/`.
- **Sign helpers**: `ControlCore.imu_roll` and `gyro_rate` through the same module, so the preflight check and the
  analysis judge raw IMU values exactly as the controller sees them.
- **Configuration validators** through the same module; the PC checks a configuration before it reaches the Pico.
- **Configuration schemas**: `vehicle.json` and `flight_plan.json`. The bench writes instances; it defines no keys of
  the vehicle's.
- **Recorded log**: a bench run needs `telemetry.sink` `sd`, because it pulls `log.bin` from the card; `check_config.py`
  refuses `none`.
- **Start line**: GPIO 15 high from just before arming until the motors are stopped, and the `line_high_ticks_ms` fact,
  which places the wingman's encoder recording on the flight's time axis.
- **Outcome**: the `Outcome:` console line and `meta.txt` carry how the run ended and the device facts. The bench judges;
  the vehicle only reports.
- **Run folder**: `vehicle.json`, `flight_plan.json`, `log.tmp` or `log.bin`, `meta.txt`, and `crash.log` after a
  failure, in a folder named by the bench.
- **Deploy list**: the files the flight Pico needs. Today the list is in the bench's `pipelines/flight-runner/scripts/deploy.py`,
  which takes the vehicle's source from `flight_controller/src/` and the drivers from the root `dependencies/`. Owning
  the list and the drivers moves to the vehicle at extraction (`flight_controller/SPEC.md`, section 7).
- **Self-contained tests**: the vehicle's tests pass on their own; the bench does not run them on the vehicle's behalf,
  except as a gate before a flight.

A change to any of these is versioned by the vehicle (SPEC.md, section 6). The bench updates its submodule pointer
deliberately and reads the vehicle's changelog first.

## What the bench owns

- `bench.json`: the start angle, and the encoder's centre, sign and sampling rate.
- `specification.json`: the acceptance thresholds, read by the analyser only. The vehicle never sees it.
- The encoder recorder on the wingman, and the AS5600 driver.
- The preflight sweep and its check.
- The runner (`pipelines/flight-runner/`): session naming, validation, deploy, preflight, flight, pull, encoder merge.
- The analyser (`pipelines/flight-analyser/`).
- The flight data and the decision records about the bench.

The bench never edits a file inside the vehicle's folder as part of a run, and never imports vehicle source other than
through the PC module (`pipelines/flight-runner/scripts/vehicle_path.py` puts the vehicle's folder on the path).

## No legacy form

Runs recorded before the split are discarded and regenerated on the new layout; no loader or analysis path keeps the
single-file configuration form alive. A run folder holds the split files only.

## Run-folder layout after the split

On the PC, `test_runs/flights/<session>/` holds:

- from the vehicle (pulled from the SD card): `vehicle.json`, `flight_plan.json`, `log.csv` (decoded from `log.bin`),
  `meta.txt` folded into `session.json`, and `crash.log` when present;
- from the bench, put there by the PC at pull time: `bench.json` and `specification.json`;
- the bench's own files: `session.json`, `run.log`, the encoder recording (`encoder_stream.txt`, `encoder.csv`), the
  preflight files, and `analysis/`.

Each configuration file is a raw copy, never re-serialised.

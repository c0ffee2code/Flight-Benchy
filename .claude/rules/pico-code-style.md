---
paths:
  - "flight_controller/src/**/*.py"
  - "bench/**/*.py"
  - "tools/**/*.py"
  - "pipelines/flight-runner/scripts/preflight_sweep.py"
  - "pipelines/flight-runner/scripts/motor_check.py"
---

# Naming and style of the MicroPython code

The code that runs on the Pico is MicroPython on a microcontroller, not a published CPython package. These rules keep it plain.

- **No `_` prefix for visibility.** Functions, methods, attributes and module names are named plainly
  (`check_imu_staleness`, not `_check_imu_staleness`). MicroPython has no visibility enforcement, so the prefix
  only misleads. Not affected: `_thread` (a stdlib module), `__init__`, and `for _ in range(n)`. Older code in
  `flight_controller/src/telemetry/recorder.py` still has underscore names; new code does not add more.
- **No magic numbers or strings.** Pins, paths, timings and limits are named constants (`const()` for integers).
- **Imports at the top of the file**, never mixed into logic.
- **Names say what something does, not which part it talks to**: `read_rtc`, not `read_pcf8523`.
- **Hardware concerns stay in the module that owns the hardware.** For example, the SD card's mount and unmount
  live inside `SdSink`, the motors' arming and stopping inside `motors.py`.
- **ASCII only** in strings and comments that reach the console: write `->` and `deg`, not arrows or degree signs.
  The Windows console's code page cannot print them.

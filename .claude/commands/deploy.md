Run `python flight_controller/tools/deploy.py $ARGUMENTS` and report the result.

No flag: uploads `vehicle.json` + `flight_plan.json` only (use after a change of the configuration).
`--full`: uploads the configuration files + all source files (use after source code changes) and removes stale files of earlier layouts (`main.py`, `ui.py`, ...).
`--session NAME`: also uploads `session_name.txt` (run.py does this for every flight).
Every successful deploy ends with a hard reset of the Pico (bidirectional DShot captures need a fresh VM).

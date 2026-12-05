Ask the user to confirm the bench is set up before running: the lever free to move, the wingman connected, the
flight Pico deployed (`deploy.py --full`). Run `python pipelines/flight-runner/preflight.py` and report the result.

Each motor in turn (M2, M1, M4, M3) pushes its lever end down while the wingman records the encoder; the PC checks that
every motor pushes its own end, that the IMU follows the encoder (the same sign contracts as the analyser's invariants)
and that the lever ends at the start position, M1 end down. `run.py` runs the same stage before every flight; this
command is for checking the bench after a reassembly. The files (`preflight.json`, `preflight_imu.csv`,
`preflight_encoder.csv`) land in the folder the script prints. Report every FAIL and WARN line with its detail.

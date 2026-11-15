Ask the user to confirm the bench is set up before running. Run `python pipelines/flight-runner/scripts/pico_run.py pipelines/flight-runner/scripts/reset_position.py` and report the result (it hard-resets the Pico first: arming needs a fresh interpreter).

Wait for "Done -- M1 end at restrictor." before confirming completion. Takes ~10 seconds total (arming alone is 2 s or more: every ESC must reply before ARMED).

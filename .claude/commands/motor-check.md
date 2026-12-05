Ask the user to confirm the bench is set up and the lever is free to move before running.

Run `python pipelines/flight-runner/scripts/pico_run.py pipelines/flight-runner/scripts/motor_check.py` and report the result (it hard-resets the Pico first: arming needs a fresh interpreter).

Arms all four motors, then spins each one alone at throttle 100 for 2 s and prints its real-eRPM reply count and median eRPM. Which lever end each motor pushes down is checked from the encoder by the preflight sweep (`/preflight`), not by eye.

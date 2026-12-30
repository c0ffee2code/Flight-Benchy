Ask the user to confirm the bench is set up and the lever is free to move before running.

Run `python flight_controller/tools/pico_run.py flight_controller/tools/motor_check.py` and report the result (it hard-resets the Pico first: arming needs a fresh interpreter).

Arms all four motors, then spins each one alone at throttle 100 for 2 s and prints its real-eRPM reply count and median eRPM. Which lever end each motor pushes down is checked from the encoder by the preflight sweep (`/preflight`), not by eye.

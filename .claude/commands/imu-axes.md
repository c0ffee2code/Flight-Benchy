Ask the user to confirm the bench is set up before running: the frame secured so it can be tilted by hand, nothing armed, the flight Pico powered and connected on COM7.

Then run, in order:

1. `python pipelines/flight-runner/scripts/deploy.py --full` and confirm every file uploaded (the readout imports `board.py`, `imu.py` and `core/attitude.py` from the Pico).
2. `python pipelines/flight-runner/scripts/pico_run.py flight_controller/src/imu_axes_check.py` (it hard-resets the Pico first).

Report the output as it is. The readout prints, about five times per second for 90 s after a 5 s settle, the roll, pitch and yaw in degrees (from the game rotation vector) and the gyro x, y, z in deg/s, all raw: no configuration sign and no lever formula applied. It never arms the motors and never touches the SD card. Tell the user to hold the frame still during the settle, then tilt it about one axis at a time; Ctrl-C ends the readout early.

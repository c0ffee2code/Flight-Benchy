Guided check of how the IMU is mounted. The user runs it in their own terminal, because the prompts must appear live; output captured by a tool call is only visible after the run has ended.

Ask the user to confirm the frame can be tilted by hand, nothing is armed and the flight Pico is connected on COM7. If the code on the Pico is not current, run `python pipelines/flight-runner/scripts/deploy.py --full` after they confirm.

Then give them this command to run themselves:

`python pipelines/flight-runner/scripts/pico_run.py flight_controller/src/imu_axes_check.py`

It calls out three moves (nose down, right side down, turn clockwise), and ends with a table naming the angle each move changed and its sign. Ask them to paste that table. It never arms the motors and never touches the SD card.

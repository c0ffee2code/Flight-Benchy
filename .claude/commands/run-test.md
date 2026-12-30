Run `python -m pytest -v $ARGUMENTS` from the project root and report the result.

No arguments: run the full suite, the bench's `bench/tests/` and the vehicle's `flight_controller/tests/`.
Pass a file or test name to narrow: e.g. `flight_controller/tests/test_control.py` or `-k feedforward`.
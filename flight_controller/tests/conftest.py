"""
Fixtures for the flight controller's own tests.

The flight code in ../src is put on the path, so `core/` is tested directly, and so is the folder itself, for the
`pc` package; nothing here imports `machine`.
The `cfg` fixture is the vehicle's configuration as the tests keep it: `fixtures/vehicle.json` and
`fixtures/flight_plan.json`, files of the tests' own, so nothing outside this folder is on the test path.
"""
import json
import sys
from pathlib import Path

import pytest

FLIGHT_CONTROLLER = Path(__file__).resolve().parents[1]
FIXTURES = Path(__file__).resolve().parent / "fixtures"

sys.path.insert(0, str(FLIGHT_CONTROLLER / "src"))
sys.path.insert(0, str(FLIGHT_CONTROLLER))


@pytest.fixture
def cfg():
    """The vehicle's configuration files, keyed by file name without extension."""
    return {name: json.loads((FIXTURES / (name + ".json")).read_text(encoding="utf-8"))
            for name in ("vehicle", "flight_plan")}


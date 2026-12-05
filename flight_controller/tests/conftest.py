"""
Fixtures for the flight controller's own tests.

The flight code in ../src is put on the path, so `core/` is tested directly; nothing here imports `machine`.
The `cfg` fixture is the run configuration at the project root: these tests check the vehicle against the gains and
limits it is actually run with. A flight controller repository of its own needs a config of its own here.
"""
import json
import sys
from pathlib import Path

import pytest

FLIGHT_CONTROLLER = Path(__file__).resolve().parents[1]
CONFIG_PATH = FLIGHT_CONTROLLER.parent / "config.json"

sys.path.insert(0, str(FLIGHT_CONTROLLER / "src"))


@pytest.fixture
def cfg():
    with open(CONFIG_PATH) as f:
        return json.load(f)

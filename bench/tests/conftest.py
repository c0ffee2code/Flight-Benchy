"""
Shared pytest fixtures for the PC pipeline tests in this directory (the flight controller's own tests are in
flight_controller/tests).

pytest loads this file automatically before any test module — fixtures defined
here are available to every test_*.py file without an explicit import.
"""
import json
from pathlib import Path

import pytest


@pytest.fixture
def cfg():
    """The project's three configuration files, keyed by file name without extension."""
    root = Path(__file__).resolve().parents[2]
    paths = {"vehicle": root / "flight_controller" / "config" / "vehicle.json",
             "flight_plan": root / "flight_controller" / "config" / "flight_plan.json",
             "bench": root / "bench" / "bench.json"}
    return {name: json.loads(path.read_text(encoding="utf-8")) for name, path in paths.items()}

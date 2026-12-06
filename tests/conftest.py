"""
Shared pytest fixtures for the PC pipeline tests in this directory (the flight controller's own tests are in
flight_controller/tests).

pytest loads this file automatically before any test module — fixtures defined
here are available to every test_*.py file without an explicit import.
"""
import sys
import json
from pathlib import Path

sys.path.insert(0, str(Path(__file__).parent.parent / "flight_controller" / "src"))

import pytest


@pytest.fixture
def cfg():
    """The project's three configuration files, keyed by file name without extension."""
    root = Path(__file__).parent.parent
    return {name: json.loads((root / (name + ".json")).read_text(encoding="utf-8"))
            for name in ("vehicle", "flight_plan", "bench")}

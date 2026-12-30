"""Importing this module makes the vehicle's `pc` package and its `deploy` tool importable.

The one place the bench does so. The two are everything the bench imports from the vehicle (bench/SPEC.md).
"""
import sys
from pathlib import Path

VEHICLE = Path(__file__).resolve().parents[3] / "flight_controller"
for folder in (str(VEHICLE), str(VEHICLE / "tools")):
    if folder not in sys.path:
        sys.path.insert(0, folder)

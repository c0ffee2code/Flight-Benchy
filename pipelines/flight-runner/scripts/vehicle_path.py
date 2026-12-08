"""Importing this module puts the vehicle's folder on sys.path, so `from pc import ...` works.

The one place the bench does so. `pc` is everything the bench imports from the vehicle (SPEC-bench.md).
"""
import sys
from pathlib import Path

VEHICLE = str(Path(__file__).resolve().parents[3] / "flight_controller")
if VEHICLE not in sys.path:
    sys.path.insert(0, VEHICLE)

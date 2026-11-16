"""PC-side config validation (check_config.py) -- refuses before anything reaches the Pico."""
import copy
import sys
from pathlib import Path

import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "pipelines" / "flight-runner" / "scripts"))

import check_config  # noqa: E402


def fitting(cfg, base, low, high, output_limit):
    cfg = copy.deepcopy(cfg)
    cfg["vehicle"]["motor"].update(base_throttle=base, throttle_min=low, throttle_max=high)
    cfg["vehicle"]["loops"]["rate"]["pid"]["output_limit"] = output_limit
    return cfg


def test_driver_limits_are_read_from_the_driver_source():
    floor, ceiling = check_config.dshot_limits()
    assert 0 < floor < ceiling


def test_config_inside_driver_range_passes(cfg):
    floor, ceiling = check_config.dshot_limits()
    check_config.validate(fitting(cfg, 200, floor, ceiling, 100), floor, ceiling)


def test_throttle_max_above_ceiling_is_refused(cfg):
    floor, ceiling = check_config.dshot_limits()
    with pytest.raises(ValueError, match="throttle_max"):
        check_config.validate(fitting(cfg, 200, floor, ceiling + 1, 100), floor, ceiling)


def test_output_limit_beyond_range_is_refused(cfg):
    floor, ceiling = check_config.dshot_limits()
    with pytest.raises(ValueError, match="output_limit"):
        check_config.validate(fitting(cfg, 200, floor, ceiling, 400), floor, ceiling)


def test_missing_duration_is_refused(cfg):
    floor, ceiling = check_config.dshot_limits()
    cfg = fitting(cfg, 200, floor, ceiling, 100)
    cfg["session"]["duration_s"] = None
    with pytest.raises(ValueError, match="duration_s"):
        check_config.validate(cfg, floor, ceiling)

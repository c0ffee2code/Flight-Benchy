"""PC-side config validation (check_config.py) -- refuses before anything reaches the Pico."""
import ast
import copy
import sys
from pathlib import Path

import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / "bench" / "flight-runner" / "scripts"))

import check_config  # noqa: E402


def fitting(cfg, base, low, high, output_limit):
    """A copy of cfg that a bench run accepts: these throttles, and telemetry recorded on the SD card."""
    cfg = copy.deepcopy(cfg)
    cfg["vehicle"]["telemetry"]["sink"] = "sd"
    cfg["vehicle"]["motor"].update(base_throttle=base, throttle_min=low, throttle_max=high)
    cfg["vehicle"]["loops"]["rate"]["pid"]["output_limit"] = output_limit
    return cfg


def test_driver_limits_are_read_from_the_driver_source():
    floor, ceiling = check_config.deploy.driver_throttle_limits()
    assert 0 < floor < ceiling


def test_config_inside_driver_range_passes(cfg):
    floor, ceiling = check_config.deploy.driver_throttle_limits()
    check_config.validate(fitting(cfg, 200, floor, ceiling, 100), floor, ceiling)


def test_throttle_max_above_ceiling_is_refused(cfg):
    floor, ceiling = check_config.deploy.driver_throttle_limits()
    with pytest.raises(ValueError, match="throttle_max"):
        check_config.validate(fitting(cfg, 200, floor, ceiling + 1, 100), floor, ceiling)


def test_output_limit_beyond_range_is_refused(cfg):
    floor, ceiling = check_config.deploy.driver_throttle_limits()
    with pytest.raises(ValueError, match="output_limit"):
        check_config.validate(fitting(cfg, 200, floor, ceiling, 400), floor, ceiling)


def test_bench_run_without_a_recorded_log_is_refused(cfg):
    floor, ceiling = check_config.deploy.driver_throttle_limits()
    cfg = fitting(cfg, 200, floor, ceiling, 100)
    cfg["vehicle"]["telemetry"]["sink"] = "none"
    with pytest.raises(ValueError, match="log.bin from the SD card"):
        check_config.validate(cfg, floor, ceiling)


def test_current_config_passes(cfg):
    check_config.validate_bench(cfg)


def test_missing_encoder_key_is_refused(cfg):
    floor, ceiling = check_config.deploy.driver_throttle_limits()
    cfg = fitting(cfg, 200, floor, ceiling, 100)
    del cfg["bench"]["encoder"]["sample_hz"]
    with pytest.raises(KeyError, match="sample_hz"):
        check_config.validate(cfg, floor, ceiling)


def test_missing_bench_encoder_key_is_refused_by_the_check(cfg):
    cfg = copy.deepcopy(cfg)
    del cfg["bench"]["encoder"]["invert"]
    with pytest.raises(KeyError, match="invert"):
        check_config.validate_bench(cfg)


def test_load_config_reads_the_vehicles_and_the_benchs_files(cfg):
    assert check_config.load_config() == cfg


def test_axis_center_outside_encoder_range_is_refused(cfg):
    cfg = copy.deepcopy(cfg)
    cfg["bench"]["encoder"]["axis_center"] = 4096
    with pytest.raises(ValueError, match="axis_center"):
        check_config.validate_bench(cfg)


def test_imu_invert_is_read_from_the_vehicle(cfg):
    cfg = copy.deepcopy(cfg)
    del cfg["vehicle"]["sensor_orientation"]
    with pytest.raises(KeyError, match="sensor_orientation"):
        check_config.check_configuration(cfg["vehicle"], cfg["flight_plan"], *check_config.deploy.driver_throttle_limits())


def test_flight_longer_than_the_encoder_recording_is_refused(cfg):
    floor, ceiling = check_config.deploy.driver_throttle_limits()
    cfg = fitting(cfg, 200, floor, ceiling, 100)
    cfg["flight_plan"]["duration_s"] = check_config.encoder_stream.MAX_RECORD_S
    with pytest.raises(ValueError, match="encoder recording"):
        check_config.validate(cfg, floor, ceiling)


def test_missing_duration_is_refused(cfg):
    floor, ceiling = check_config.deploy.driver_throttle_limits()
    cfg = fitting(cfg, 200, floor, ceiling, 100)
    cfg["flight_plan"]["duration_s"] = None
    with pytest.raises(ValueError, match="duration_s"):
        check_config.validate(cfg, floor, ceiling)


def test_a_startup_ramp_that_never_advances_is_refused(cfg):
    floor, ceiling = check_config.deploy.driver_throttle_limits()
    bad = fitting(cfg, 200, floor, ceiling, 100)
    bad["vehicle"]["startup"]["ramp_step"] = 0
    with pytest.raises(ValueError, match="ramp_step"):
        check_config.validate(bad, floor, ceiling)


def test_a_fuse_limit_that_is_not_positive_is_refused(cfg):
    floor, ceiling = check_config.deploy.driver_throttle_limits()
    bad = fitting(cfg, 200, floor, ceiling, 100)
    bad["vehicle"]["fuses"]["grv_stale_ms"] = 0
    with pytest.raises(ValueError, match="grv_stale_ms"):
        check_config.validate(bad, floor, ceiling)


def test_longest_arming_is_read_from_the_driver_and_the_vehicle():
    assert check_config.deploy.longest_arming_ms() > 2000


def test_a_startup_that_outlasts_the_recording_allowance_is_refused(cfg):
    floor, ceiling = check_config.deploy.driver_throttle_limits()
    bad = fitting(cfg, 200, floor, ceiling, 100)
    bad["vehicle"]["startup"]["settle_ms"] = check_config.encoder_stream.LINE_HIGH_OVERHEAD_S * 1000
    with pytest.raises(ValueError, match="vehicle.startup"):
        check_config.validate(bad, floor, ceiling)


def test_the_current_startup_fits_the_recording_allowance(cfg):
    check_config.check_startup_fits_recording(cfg["vehicle"], check_config.deploy.longest_arming_ms())


def test_the_bench_uses_only_the_published_functions_of_the_deploy_tool():
    """The vehicle may rename anything in its deploy tool that its SPEC.md does not offer to a consumer."""
    published = {"deploy", "hard_reset", "source_uploads", "config_uploads", "driver_throttle_limits",
                 "longest_arming_ms", "COM_PORT"}
    bench = Path(__file__).resolve().parents[1]
    for path in bench.rglob("*.py"):
        for node in ast.walk(ast.parse(path.read_text(encoding="utf-8"))):
            if isinstance(node, ast.Attribute) and isinstance(node.value, ast.Name) and node.value.id == "deploy":
                assert node.attr in published, (path.name, node.attr)

"""
preflight_check.py -- judge the preflight sweep: does each motor push its own end, does the IMU follow the encoder?

Run from project root:
  python bench/flight-runner/scripts/preflight_check.py <session folder>

Reads, from the session folder: preflight_sweep.log (the flight Pico's console from preflight_sweep.py) and
preflight_encoder_stream.txt (the wingman's recording, record_encoder.py); and the configuration files (vehicle.json, flight_plan.json, bench.json) as check_config.py loads them.
Writes preflight.json, preflight_imu.csv and preflight_encoder.csv into the folder. Exit 0 when no check failed.

The IMU is converted to angle and rate by the flight controller's own ControlCore, so the sweep is judged on exactly
what the controller sees. The sign checks share their thresholds with the analyser's invariants (bench_contracts.py).

Checks:
  encoder-recording    the wingman's recording is complete (no lost samples, ended with the start line)
  imu-samples          enough IMU samples, none dropped
  motor-end-M<n>       at the end of each push the lever is at the pushing motor's end: M1/M3 positive, M2/M4 negative
  imu-enc-position-agreement, gyro-rate-sign, imu-enc-rate-agreement   the invariants' sign contracts
  imu-enc-lag          lag between gyro rate and encoder rate (WARN only): shows whether the two boards' clocks align
  final-position       the lever ends within the start tolerance of bench.start_angle_deg
"""
import csv
import io
import json
import sys
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[3]
sys.path.insert(0, str(ROOT / "bench" / "flight-analyser" / "scripts"))
sys.path.insert(0, str(Path(__file__).resolve().parent))

import bench_contracts  # noqa: E402
import check_config  # noqa: E402
import encoder_stream  # noqa: E402
import vehicle_path  # noqa: E402,F401  (makes the vehicle's `pc` package importable)
from pc import ControlCore  # noqa: E402

SWEEP_LOG_FILE = "preflight_sweep.log"
STREAM_FILE = "preflight_encoder_stream.txt"
RESULT_FILE = "preflight.json"
IMU_CSV_FILE = "preflight_imu.csv"
ENCODER_CSV_FILE = "preflight_encoder.csv"

# Motors 1 and 3 push the M1 end down (positive angle); 2 and 4 the M2 end (negative)
MOTOR_END_SIGN = {1: 1, 2: -1, 3: 1, 4: -1}
END_FRACTION = 0.5            # at a push's end |angle| must reach this fraction of |start_angle_deg|
PHASE_END_WINDOW_MS = 200     # the angle at a push's end: encoder mean over its last this-many ms
MIN_IMU_SAMPLES = 100
LAG_GRID_MS = 5.0
LAG_SEARCH_MS = 200.0
LAG_WARN_MS = 30.0

PASS, FAIL, WARN = "PASS", "FAIL", "WARN"


def result(name, status, value, threshold, detail=None):
    return {"name": name, "status": status,
            "value": None if value is None or (isinstance(value, float) and np.isnan(value)) else round(float(value), 4),
            "threshold": threshold, "detail": detail}


def parse_sweep(text):
    """The sweep's console -> (facts, phases, samples). samples: (t_ms, phase, qr, qi, gx) rows."""
    facts, phases, samples = None, [], []
    for line in text.splitlines():
        line = line.strip()
        if line.startswith("PREFLIGHT "):
            facts = encoder_stream.parse_fields(line[len("PREFLIGHT "):])
        elif line.startswith("PHASE "):
            parts = line.split()
            fields = encoder_stream.parse_fields(" ".join(parts[2:]))
            phases.append({"phase": int(parts[1]), "motor": fields["motor"],
                           "start_ms": fields["start_ms"], "end_ms": fields["end_ms"]})
        elif line.startswith("S "):
            t_ms, phase, qr, qi, gx = line.split()[1:]
            samples.append((int(t_ms), int(phase), float(qr), float(qi), float(gx)))
    if facts is None:
        raise ValueError("no PREFLIGHT line: the sweep did not complete")
    return facts, phases, samples


def estimate_lag_ms(t_ms, gyro_x, enc_t_ms, enc_deg):
    """Lag of the gyro rate behind the encoder's rate, in ms (positive: the gyro is late). Contract gyro_x = -phi_dot."""
    start, end = max(t_ms[0], enc_t_ms[0]), min(t_ms[-1], enc_t_ms[-1])
    grid = np.arange(start, end, LAG_GRID_MS)
    if len(grid) < 4:
        return float("nan"), float("nan")
    gyro = np.interp(grid, t_ms, gyro_x)
    enc_rate = -np.gradient(np.interp(grid, enc_t_ms, enc_deg), grid / 1000.0)
    best_lag, best_corr = float("nan"), -np.inf
    max_shift = int(LAG_SEARCH_MS / LAG_GRID_MS)
    for k in range(-max_shift, max_shift + 1):
        if k >= 0:
            c = bench_contracts.pearson(gyro[k:], enc_rate[:len(grid) - k])
        else:
            c = bench_contracts.pearson(gyro[:len(grid) + k], enc_rate[-k:])
        if np.isfinite(c) and c > best_corr:
            best_lag, best_corr = k * LAG_GRID_MS, c
    return best_lag, best_corr


def check(sweep_text, stream_text, cfg):
    """Judge one sweep. Returns (preflight result dict, IMU CSV text, encoder CSV text)."""
    checks = []
    stream = encoder_stream.parse_stream(stream_text)
    checks.append(result("encoder-recording", PASS if stream.valid else FAIL, len(stream.index), "complete",
                         "; ".join(stream.problems) or None))
    facts, phases, samples = parse_sweep(sweep_text)
    enough = len(samples) >= MIN_IMU_SAMPLES and not facts.get("overflow")
    checks.append(result("imu-samples", PASS if enough else FAIL, len(samples),
                         f">= {MIN_IMU_SAMPLES}, no overflow", None if enough else f"overflow={facts.get('overflow')}"))
    if not stream.valid or len(stream.index) < 2 or len(samples) < 2:
        return summarise(checks), "", ""

    encoder = cfg["bench"]["encoder"]
    enc_t_ms = encoder_stream.flight_times_ms(stream, facts["line_high_ticks_ms"])
    enc_deg = encoder_stream.angles_deg(stream, encoder["axis_center"], encoder["invert"])
    start_angle = cfg["bench"]["start_angle_deg"]

    core = ControlCore(cfg["vehicle"], cfg["flight_plan"])
    t_ms = np.array([s[0] for s in samples], dtype=float)
    imu_roll = np.array([core.imu_roll(s[2], s[3]) for s in samples])
    gyro_x = np.array([core.gyro_rate(s[4]) for s in samples])
    try:
        enc_at_imu = encoder_stream.interpolate_at(enc_t_ms, enc_deg, t_ms)
    except ValueError as e:
        checks.append(result("time-alignment", FAIL, None, "IMU samples inside the encoder recording", str(e)))
        return summarise(checks), "", ""

    min_end_deg = END_FRACTION * abs(start_angle)
    for p in phases:
        window = (enc_t_ms >= p["end_ms"] - PHASE_END_WINDOW_MS) & (enc_t_ms <= p["end_ms"])
        angle = float(np.mean(enc_deg[window])) if window.any() else float("nan")
        expected = MOTOR_END_SIGN[p["motor"]]
        ok = np.isfinite(angle) and angle * expected >= min_end_deg
        end_name = "M1 end (positive)" if expected > 0 else "M2 end (negative)"
        checks.append(result(f"motor-end-M{p['motor']}", PASS if ok else FAIL, angle,
                             f"{end_name}, |angle| >= {min_end_deg:.1f}deg",
                             None if ok else f"M{p['motor']} pushed: encoder at {angle:+.1f}deg, expected the {end_name}"))

    t_s = t_ms / 1000.0
    for name, value, threshold, ok in (
        ("imu-enc-position-agreement", bench_contracts.position_agreement(imu_roll, enc_at_imu),
         f"> +{bench_contracts.POSITION_AGREEMENT_MIN}", lambda c: c > bench_contracts.POSITION_AGREEMENT_MIN),
        ("gyro-rate-sign", bench_contracts.gyro_rate_sign(gyro_x, enc_at_imu, t_s),
         f"< {bench_contracts.GYRO_RATE_SIGN_MAX}", lambda c: c < bench_contracts.GYRO_RATE_SIGN_MAX),
        ("imu-enc-rate-agreement", bench_contracts.rate_agreement(imu_roll, enc_at_imu, t_s),
         f"> +{bench_contracts.RATE_AGREEMENT_MIN}", lambda c: c > bench_contracts.RATE_AGREEMENT_MIN),
    ):
        passed = np.isfinite(value) and ok(value)
        checks.append(result(name, PASS if passed else FAIL, value, threshold,
                             None if passed else f"corr={value:+.3f}; check vehicle.sensor_orientation.imu_invert, "
                                                 f"bench.encoder.invert and vehicle.signs.gyro_sign"))

    lag_ms, lag_corr = estimate_lag_ms(t_ms, gyro_x, enc_t_ms, enc_deg)
    lag_ok = np.isfinite(lag_ms) and abs(lag_ms) <= LAG_WARN_MS
    checks.append(result("imu-enc-lag", PASS if lag_ok else WARN, lag_ms, f"|lag| <= {LAG_WARN_MS}ms (WARN)",
                         f"best corr={lag_corr:+.3f}" + ("" if lag_ok else "; the two boards' samples may be misaligned")))

    last_end = phases[-1]["end_ms"] if phases else t_ms[-1]
    after = enc_t_ms >= last_end
    final = float(np.mean(enc_deg[after])) if after.any() else float(enc_deg[-1])
    final_ok = abs(final - start_angle) <= bench_contracts.START_TOLERANCE_DEG
    checks.append(result("final-position", PASS if final_ok else FAIL, final,
                         f"{start_angle}deg +/- {bench_contracts.START_TOLERANCE_DEG}deg",
                         None if final_ok else "the lever did not end at the start position"))

    imu_csv = io.StringIO()
    writer = csv.writer(imu_csv, lineterminator="\n")
    writer.writerow(("T_MS", "PHASE", "IMU_ROLL", "GYRO_X", "ENC_ROLL"))
    for s, roll, rate, enc in zip(samples, imu_roll, gyro_x, enc_at_imu):
        writer.writerow((s[0], s[1], f"{roll:.3f}", f"{rate:.3f}", f"{enc:.3f}"))
    return summarise(checks, facts, phases), imu_csv.getvalue(), encoder_stream.encoder_csv(stream, enc_t_ms, enc_deg)


def summarise(checks, facts=None, phases=None):
    failed = [c["name"] for c in checks if c["status"] == FAIL]
    return {"status": "fail" if failed else "pass", "failed": failed, "facts": facts, "phases": phases, "checks": checks}


def main():
    if len(sys.argv) != 2:
        sys.exit("Usage: preflight_check.py <session folder>")
    folder = Path(sys.argv[1])
    cfg = check_config.load_config()
    try:
        summary, imu_csv, enc_csv = check((folder / SWEEP_LOG_FILE).read_text(encoding="utf-8", errors="replace"),
                                          (folder / STREAM_FILE).read_text(encoding="utf-8", errors="replace"), cfg)
    except (OSError, ValueError) as e:
        summary = summarise([result("preflight-input", FAIL, None, "readable sweep and recording", str(e))])
        imu_csv = enc_csv = ""
    (folder / RESULT_FILE).write_text(json.dumps(summary, indent=2) + "\n", encoding="utf-8")
    if imu_csv:
        (folder / IMU_CSV_FILE).write_text(imu_csv, encoding="utf-8")
    if enc_csv:
        (folder / ENCODER_CSV_FILE).write_text(enc_csv, encoding="utf-8")
    for c in summary["checks"]:
        print(f"{c['status']:4}  {c['name']:28} {c['value']}  ({c['threshold']}){'  ' + c['detail'] if c['detail'] else ''}")
    print("Preflight " + summary["status"] + (": " + ", ".join(summary["failed"]) if summary["failed"] else ""))
    sys.exit(1 if summary["failed"] else 0)


if __name__ == "__main__":
    main()

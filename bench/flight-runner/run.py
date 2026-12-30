"""
run.py -- one flight, orchestrated from the PC, end to end.

  python bench/flight-runner/run.py

Steps: name the session and create its folder + session.json -> tests -> config
check (on the PC, before anything reaches the Pico) -> wingman connected -> deploy
config + session name (hard reset) -> preflight sweep -> hard reset -> flight (mpremote
run, console teed to run.log) -> pull the session off the SD card (pull_flights.py
merges the wingman's encoder recording into log.csv) -> analyse. A failure before the flight is recorded in
session.json as start_failure, a failed pull as pull_failure, a failed encoder merge
as record_failure.

The encoder is bench equipment on the wingman (the second Pico), not on the flight
Pico: record_encoder.py records it for the preflight sweep and again for the flight,
timed from the start line the flight Pico drives (encoder_stream.py).

Preflight: each motor in turn pushes its lever end down (preflight_sweep.py on the
flight Pico) while the wingman records the encoder; preflight_check.py then checks
the motor-to-end mapping and that the IMU follows the encoder, and the lever ends at
the start position. A failed preflight stops the run before any closed-loop flight.

The Pico reports facts (console summary, meta.txt); the PC records them in
bench/test_runs/flights/<session>/session.json and judges. Prints one JSON line on
stdout: {"status": "completed" | "failed", "stage", "run_id", ...}.
"""
import contextlib
import hashlib
import json
import os
import re
import subprocess
import sys
import threading
from datetime import datetime
from pathlib import Path

SCRIPTS = Path(__file__).parent / "scripts"
sys.path.insert(0, str(SCRIPTS))
import check_config  # noqa: E402  (scripts/ is not a package)
import encoder_stream  # noqa: E402
import record_encoder  # noqa: E402
import vehicle_path  # noqa: E402,F401  (makes the vehicle's deploy tool importable)
import deploy  # noqa: E402

ROOT = Path(__file__).resolve().parents[2]
FLIGHTS_DIR = ROOT / "bench" / "test_runs" / "flights"
ANALYSER = ROOT / "bench" / "flight-analyser" / "run.py"
COM_PORT = deploy.COM_PORT
PYTHON = sys.executable

MANIFEST_FILE = "session.json"
RUN_LOG_FILE = "run.log"

# Flight time beyond duration_s: arming (up to its timeout), settle, prespin, IMU start, SD close
FLIGHT_OVERHEAD_S = 60
SD_FILL_BYTES_PER_S = 150_000  # measured ~218 KB/s at 25MHz SPI; 150 KB/s is a conservative floor
PREFLIGHT_TIMEOUT_S = 120        # IMU start, arming (up to its timeout), four pushes, printing the samples
PREFLIGHT_RECORD_S = 90          # longest the start line stays high during the sweep
RECORDER_START_TIMEOUT_S = 90    # upload, reset and start of the wingman's recorder
RECORDER_FINISH_S = 15           # after the flight Pico exits; the recorder ends 30 ms after the line drops

FLIGHT_SCRIPT = ROOT / "flight_controller" / "src" / "flight.py"
PREFLIGHT_SWEEP = SCRIPTS / "preflight_sweep.py"
PREFLIGHT_CHECK = SCRIPTS / "preflight_check.py"
RECORD_ENCODER = SCRIPTS / "record_encoder.py"
PREFLIGHT_SWEEP_LOG = "preflight_sweep.log"
PREFLIGHT_STREAM_FILE = "preflight_encoder_stream.txt"
PREFLIGHT_RESULT_FILE = "preflight.json"
FLIGHT_STREAM_FILE = encoder_stream.FLIGHT_STREAM_FILE   # merged into log.csv by pull_flights.py
LOG_CSV_FILE = encoder_stream.LOG_CSV_FILE

OUTCOME_RE = re.compile(r"^Outcome: (.*)$", re.MULTILINE)


def error_summary(text, returncode):
    lines = [ln for ln in text.splitlines() if ln.strip()]
    return lines[-1] if lines else f"exit code {returncode}"


def fail(stage, run_id=None, error_summary="", rig_state="ok"):
    print(json.dumps({
        "status": "failed",
        "stage": stage,
        "run_id": run_id,
        "error_summary": error_summary,
        "rig_state": rig_state,
    }))
    sys.exit(1)


def session_name(now):
    """The run folder name, chosen by the PC: the Pico has no clock of its own."""
    return now.strftime("%Y-%m-%d_%H-%M-%S")


def git_state():
    commit = subprocess.run(["git", "rev-parse", "HEAD"], capture_output=True, text=True, cwd=ROOT).stdout.strip()
    dirty = bool(subprocess.run(["git", "status", "--porcelain"], capture_output=True, text=True, cwd=ROOT).stdout.strip())
    return commit or None, dirty


def build_manifest(session, started, argv, commit, dirty, config_bytes):
    return {
        "session": session,
        "started": started.isoformat(timespec="seconds"),
        "command": argv,
        "git_commit": commit,
        "git_tree_dirty": dirty,
        "config_sha256": hashlib.sha256(config_bytes).hexdigest(),
        "start_failure": None,   # set when the flight never started: {"stage", "message"}
        "outcome": None,         # the Pico's own "Outcome:" line; None when it printed none
    }


def write_manifest(folder, manifest):
    (folder / MANIFEST_FILE).write_text(json.dumps(manifest, indent=2) + "\n", encoding="utf-8")


def run_on_pico(script, log_path, timeout_s):
    """Run a script on the flight Pico, teeing its console to log_path. Returns (returncode, console, timed_out)."""
    proc = subprocess.Popen(
        [PYTHON, "-m", "mpremote", "connect", COM_PORT, "run", str(script)],
        stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True, encoding="utf-8", errors="replace",
    )
    timed_out = []
    watchdog = threading.Timer(timeout_s, lambda: (timed_out.append(True), proc.kill()))
    watchdog.start()
    lines = []
    try:
        with open(log_path, "w", encoding="utf-8") as log:
            for line in proc.stdout:
                sys.stderr.write(line)
                log.write(line)
                lines.append(line)
        proc.wait()
    finally:
        watchdog.cancel()
    return proc.returncode, "".join(lines), bool(timed_out)


class RecorderError(Exception):
    pass


def start_recorder(out_path, max_record_s, upload):
    """Start record_encoder.py and return its process once the wingman is waiting for the start line."""
    args = [PYTHON, str(RECORD_ENCODER), "--out", str(out_path), "--max-record-s", str(max_record_s)]
    if not upload:
        args.append("--no-upload")
    proc = subprocess.Popen(args, stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True,
                            encoding="utf-8", errors="replace")
    seen = []
    timer = threading.Timer(RECORDER_START_TIMEOUT_S, proc.kill)
    timer.start()
    try:
        for line in proc.stdout:
            sys.stderr.write("[wingman] " + line)
            seen.append(line)
            if line.startswith(record_encoder.RECORDING_MARKER):
                return proc
    finally:
        timer.cancel()
    proc.wait()
    raise RecorderError(error_summary("".join(seen), proc.returncode))


def finish_recorder(proc, timeout_s=RECORDER_FINISH_S):
    """Wait for the recorder to end; kill it after timeout_s. Returns its exit code (None when killed)."""
    killed = False
    try:
        out, _ = proc.communicate(timeout=timeout_s)
    except subprocess.TimeoutExpired:
        proc.kill()
        out, _ = proc.communicate()
        killed = True
    for line in out.splitlines():
        sys.stderr.write("[wingman] " + line + "\n")
    return None if killed else proc.returncode


def run_preflight(folder):
    """Sweep the lever while the wingman records, then judge the sweep on the PC.

    The flight Pico must be in a fresh interpreter. Writes the sweep's files into folder. Returns None when
    the preflight passed, otherwise (message, rig_state).
    """
    try:
        recorder = start_recorder(folder / PREFLIGHT_STREAM_FILE, PREFLIGHT_RECORD_S, upload=True)
    except RecorderError as e:
        return f"encoder recorder did not start: {e}", "ok"  # nothing was armed
    returncode, console, timed_out = run_on_pico(PREFLIGHT_SWEEP, folder / PREFLIGHT_SWEEP_LOG, PREFLIGHT_TIMEOUT_S)
    finish_recorder(recorder)
    if timed_out:
        # Killing mpremote leaves the sweep running on the Pico; a reset ends the DShot signal
        quiet_hard_reset()
        return f"preflight sweep killed after {PREFLIGHT_TIMEOUT_S}s", "needs_human"
    if returncode != 0:
        return error_summary(console, returncode), "needs_human"
    r = subprocess.run([PYTHON, str(PREFLIGHT_CHECK), str(folder)], capture_output=True, text=True)
    sys.stderr.write(r.stdout)
    sys.stderr.write(r.stderr)
    if r.returncode != 0:
        return error_summary(r.stdout + r.stderr, r.returncode), "needs_human"
    return None


def read_manifest(folder):
    """session.json as on disk: pull_flights.py folds the Pico's meta.txt into it."""
    return json.loads((folder / MANIFEST_FILE).read_text(encoding="utf-8"))


def quiet_deploy(**kwargs):
    """deploy.deploy() with its progress on stderr: stdout carries only this script's JSON result."""
    with contextlib.redirect_stdout(sys.stderr):
        return deploy.deploy(**kwargs)


def quiet_hard_reset():
    with contextlib.redirect_stdout(sys.stderr):
        return deploy.hard_reset()


def main():
    os.chdir(ROOT)

    # First step of every run: the session folder and its record, so that every later
    # failure -- including a refused config -- is kept with the session it belongs to
    started = datetime.now()
    session = session_name(started)
    folder = FLIGHTS_DIR / session
    folder.mkdir(parents=True, exist_ok=False)
    config_bytes = b"".join(path.read_bytes() for path in check_config.CONFIG_PATHS.values())
    commit, dirty = git_state()
    manifest = build_manifest(session, started, sys.argv, commit, dirty, config_bytes)
    write_manifest(folder, manifest)

    def start_failure(stage, message, rig_state="ok"):
        manifest["start_failure"] = {"stage": stage, "message": message}
        write_manifest(folder, manifest)
        fail(stage, run_id=session, error_summary=message, rig_state=rig_state)

    def pc_step(args, stage):
        r = subprocess.run(args, capture_output=True, text=True)
        sys.stderr.write(r.stdout)
        sys.stderr.write(r.stderr)
        if r.returncode != 0:
            start_failure(stage, error_summary(r.stdout + r.stderr, r.returncode))

    pc_step([PYTHON, "-m", "pytest", "-q", "--tb=short"], "tests")
    # Validated on the PC before anything is loaded into the Pico
    pc_step([PYTHON, str(SCRIPTS / "check_config.py")], "check_config")

    config = check_config.load_config()
    duration_s = config["flight_plan"]["duration_s"]
    preallocate_bytes = config["vehicle"]["telemetry"].get("preallocate_bytes", 0)
    flight_timeout = int(duration_s) + FLIGHT_OVERHEAD_S + preallocate_bytes // SD_FILL_BYTES_PER_S

    # The encoder is on the wingman: no flight, and no preflight, without it
    if record_encoder.wingman_board.find_port() is None:
        start_failure("wingman", f"the wingman Pico (ID {record_encoder.wingman_board.WINGMAN_ID}) is not connected")

    if not quiet_deploy(full=False, session=session):
        start_failure("deploy", "configuration/session upload or reset failed")

    # Preflight sweep: the deploy's reset left a fresh interpreter for arming
    failure = run_preflight(folder)
    result_path = folder / PREFLIGHT_RESULT_FILE
    if result_path.exists():
        manifest["preflight"] = json.loads(result_path.read_text(encoding="utf-8"))["status"]
        write_manifest(folder, manifest)
    if failure is not None:
        message, rig_state = failure
        start_failure("preflight", message, rig_state=rig_state)

    # The sweep ran in the VM the flight would otherwise inherit
    if not quiet_hard_reset():
        start_failure("preflight", "hard reset before the flight failed")

    try:
        # A safety stop only: the recording ends 30 ms after the start line drops
        recorder = start_recorder(folder / FLIGHT_STREAM_FILE, min(flight_timeout, encoder_stream.MAX_RECORD_S),
                                  upload=False)
    except RecorderError as e:
        start_failure("record", f"encoder recorder did not start: {e}")
    returncode, console, timed_out = run_on_pico(FLIGHT_SCRIPT, folder / RUN_LOG_FILE, flight_timeout)
    finish_recorder(recorder)
    match = OUTCOME_RE.findall(console)
    manifest["outcome"] = match[-1].strip() if match else None
    manifest["exit_code"] = returncode
    write_manifest(folder, manifest)
    if timed_out:
        # Killing mpremote leaves flight.py running on the Pico; a reset ends the DShot signal,
        # and AM32 stops the motors at its signal-loss timeout
        quiet_hard_reset()
        fail("run", run_id=session, error_summary=f"flight.py killed after {flight_timeout}s", rig_state="needs_human")
    if manifest["outcome"] is None:
        fail("run", run_id=session, error_summary=error_summary(console, returncode))

    # The SD session exists once the Pico printed "Session:"; a refusal before that leaves nothing to pull
    if "Session: " in console:
        r = subprocess.run([PYTHON, str(SCRIPTS / "pull_flights.py"), "--session", session],
                           capture_output=True, text=True)
        sys.stderr.write(r.stdout)
        sys.stderr.write(r.stderr)
        if r.returncode != 0 or not (folder / LOG_CSV_FILE).exists():
            message = error_summary(r.stdout + r.stderr, r.returncode)
            manifest["pull_failure"] = message
            write_manifest(folder, manifest)
            fail("pull", run_id=session, error_summary=message, rig_state="needs_human")

        manifest = read_manifest(folder)
        if manifest.get("record_failure") and manifest["outcome"] == "completed":
            fail("record", run_id=session, error_summary="encoder merge failed: " + manifest["record_failure"])

    if manifest["outcome"] != "completed":
        fail("run", run_id=session, error_summary=manifest["outcome"])

    r = subprocess.run([PYTHON, str(ANALYSER), session], capture_output=True, text=True)
    sys.stderr.write(r.stderr)
    try:
        analysis = json.loads(r.stdout.strip().splitlines()[-1])
    except (ValueError, IndexError):
        fail("analyse", run_id=session, error_summary=error_summary(r.stdout + r.stderr, r.returncode))
    if r.returncode != 0 or analysis.get("status") != "completed":
        # The analyser's own failure JSON (stage, partial_summary_path, ...) goes along unchanged
        print(json.dumps({"status": "failed", "stage": "analyse", "run_id": session,
                          "error_summary": analysis.get("error_summary", ""), "rig_state": "ok",
                          "analysis": analysis}))
        sys.exit(1)

    # "analysis" is the analyser's own JSON result (summary_md_path, headline_kpis, ...)
    print(json.dumps({"status": "completed", "run_id": session, "analysis": analysis}))
    sys.exit(0)


if __name__ == "__main__":
    main()

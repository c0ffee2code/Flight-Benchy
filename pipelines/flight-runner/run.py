"""
run.py -- one flight, orchestrated from the PC, end to end.

  python pipelines/flight-runner/run.py

Steps: name the session and create its folder + session.json -> tests -> config
check (on the PC, before anything reaches the Pico) -> deploy config + session name
(hard reset) -> reset position -> hard reset -> flight (mpremote run, console teed
to run.log) -> pull the session off the SD card -> analyse. A failure before the
flight is recorded in session.json as start_failure, a failed pull as pull_failure.

The Pico reports facts (console summary, meta.txt); the PC records them in
test_runs/flights/<session>/session.json and judges. Prints one JSON line on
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
import deploy  # noqa: E402  (scripts/ is not a package)

ROOT = Path(__file__).resolve().parents[2]
FLIGHTS_DIR = ROOT / "test_runs" / "flights"
ANALYSER = ROOT / "pipelines" / "flight-analyser" / "run.py"
COM_PORT = deploy.COM_PORT
PYTHON = sys.executable

MANIFEST_FILE = "session.json"
RUN_LOG_FILE = "run.log"

# Flight time beyond duration_s: arming (up to its timeout), settle, prespin, IMU start, SD close
FLIGHT_OVERHEAD_S = 60
SD_FILL_BYTES_PER_S = 150_000  # measured ~218 KB/s at 25MHz SPI; 150 KB/s is a conservative floor
RESET_POSITION_TIMEOUT_S = 60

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


def run_flight(log_path, timeout_s):
    """Run flight.py on the Pico, teeing its console to log_path. Returns (returncode, console, timed_out)."""
    proc = subprocess.Popen(
        [PYTHON, "-m", "mpremote", "connect", COM_PORT, "run", str(ROOT / "src" / "flight.py")],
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
    config_bytes = (ROOT / "src" / "config.json").read_bytes()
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

    pc_step([PYTHON, "-m", "pytest", "tests/", "-q", "--tb=short"], "tests")
    # Validated on the PC before anything is loaded into the Pico
    pc_step([PYTHON, str(SCRIPTS / "check_config.py")], "check_config")

    config = json.loads(config_bytes)
    duration_s = config["session"]["duration_s"]
    preallocate_bytes = config["bench"]["telemetry"].get("preallocate_bytes", 0)
    flight_timeout = int(duration_s) + FLIGHT_OVERHEAD_S + preallocate_bytes // SD_FILL_BYTES_PER_S

    if not quiet_deploy(full=False, session=session):
        start_failure("deploy", "config/session upload or reset failed")

    try:
        r = subprocess.run(
            [PYTHON, "-m", "mpremote", "connect", COM_PORT, "run", str(SCRIPTS / "reset_position.py")],
            capture_output=True, text=True, timeout=RESET_POSITION_TIMEOUT_S,
        )
    except subprocess.TimeoutExpired:
        # The script may still be driving M1: a reset ends the DShot signal
        quiet_hard_reset()
        start_failure("reset", f"reset_position.py timed out after {RESET_POSITION_TIMEOUT_S}s",
                      rig_state="needs_human")
    sys.stderr.write(r.stdout)
    sys.stderr.write(r.stderr)
    if r.returncode != 0:
        start_failure("reset", error_summary(r.stdout + r.stderr, r.returncode), rig_state="needs_human")
    if "Done" not in r.stdout:
        start_failure("reset", "reset_position.py exited 0 without confirming Done", rig_state="needs_human")

    # reset_position ran in the VM the flight would otherwise inherit
    if not quiet_hard_reset():
        start_failure("reset", "hard reset before the flight failed")

    returncode, console, timed_out = run_flight(folder / RUN_LOG_FILE, flight_timeout)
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
        if r.returncode != 0 or not (folder / "log.csv").exists():
            message = error_summary(r.stdout + r.stderr, r.returncode)
            manifest["pull_failure"] = message
            write_manifest(folder, manifest)
            fail("pull", run_id=session, error_summary=message, rig_state="needs_human")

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

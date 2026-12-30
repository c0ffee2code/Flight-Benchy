"""
pull_flights.py — move new flight runs from Pico SD card to bench/test_runs/flights/

Run from project root:
  python bench/flight-runner/scripts/pull_flights.py [--session NAME] [--erase]

Pulls all new runs from the SD card and deletes them from the card after
a successful byte-exact transfer. No confirmation prompt. A run counts as
pulled once its local folder has log.csv (run.py creates the folder with
session.json before the flight).

The run folder on the SD card holds the vehicle's files (vehicle.json, flight_plan.json), the log and meta.txt;
the PC adds bench.json and specification.json from bench/, copied raw.

The flight Pico has no encoder: when the session folder holds the wingman's
recording (encoder_stream.txt, written by run.py), ENC_ROLL is merged into
log.csv here, so a session pulled again by hand is merged the same way. The
outcome goes into session.json ("encoder", or "record_failure").

  --session NAME  Pull only this run (run.py passes the session it started).

  --erase  Also delete failed/ghost runs that remain on the SD card
                     after a failed transfer (e.g. empty folders, missing files).

Pico must be connected on COM7. mpremote sends Ctrl+C before running any
script — do not run this during a live stabilisation session.
"""

import base64
import json
import os
import shutil
import subprocess
import sys
import tempfile
from pathlib import Path

ROOT = Path(__file__).resolve().parents[3]
sys.path.insert(0, str(ROOT / "dependencies" / "DShot" / "driver"))
from gcr_decode import analyze_frame  # noqa: E402  (pure Python, shared with the Pico driver)
sys.path.insert(0, str(Path(__file__).resolve().parent))
import encoder_stream  # noqa: E402
import vehicle_path  # noqa: E402,F401  (makes the vehicle's `pc` package importable)
from pc import decode_records  # noqa: E402

# The encoder is not on the flight Pico: ENC_ROLL is added by merge_encoder() from the wingman's
# recording, at the position it had when the Pico logged it.
# The record carries the cycle times in microseconds (DT_US, MAX_DT_US); the CSV gives them in milliseconds with
# microsecond resolution, under the column names the analysis reads.
US_PER_MS = 1000
_LOG_CSV_HEADER  = (
    "T_MS,"
    "IMU_QR,IMU_QI,IMU_QJ,IMU_QK,IMU_GRV_ACC,GRV_LAG_MS,"
    "GYRO_X,IMU_GYRO_ACC,GYRO_LAG_MS,"
    "ANG_ERR,ANG_P,ANG_I,ANG_D,RATE_SP,RATE_ERR,RATE_P,RATE_I,"
    "RATE_D,PID_OUT,M1,M2,M3,M4,DT_MS,MAX_DT_MS,"
    "ERPM_M1,ERPM_M2,ERPM_M3,ERPM_M4"
)

# Mirror of the DShot driver's capture_mailbox.FRAME_BITS: a capture is frame | token << FRAME_BITS.
# (capture_mailbox imports micropython, so it cannot be imported here.)
CAPTURE_FRAME_BITS = 21
CAPTURE_FRAME_MASK = (1 << CAPTURE_FRAME_BITS) - 1


def capture_to_erpm(capture):
    """eRPM of one raw bidirectional DShot capture, as a CSV field.

    "" when there is no capture or the reply failed its GCR/CRC check; 0 for AM32's
    "not running" reply; otherwise the electrical RPM (shaft RPM = eRPM / pole pairs).
    A capture is not proof that the ESC replied: a silent ESC lets the receiver capture
    the driver's own frame, which can pass the CRC. Judge liveness against the command.
    """
    if capture == 0:
        return ""
    reply = analyze_frame(capture & CAPTURE_FRAME_MASK)
    if not reply["crc_ok"] or reply["erpm"] is None:
        return ""
    if reply["not_running"]:
        return "0"
    return str(round(reply["erpm"]))

PYTHON = sys.executable  # use same interpreter that's running this script

# -- Configuration -------------------------------------------------------------
COM_PORT   = "COM7"
REMOTE_DIR = "/sd/flights"
LOCAL_DIR  = Path("bench/test_runs/flights")

REQUIRED_FILES = ('vehicle.json', 'flight_plan.json', 'log.bin')
OPTIONAL_FILES = ('meta.txt', 'crash.log')   # meta.txt: device facts; crash.log: only after a failure
MANIFEST_FILE  = 'session.json'
BENCH_DIR      = ROOT / 'bench'
BENCH_FILES    = ('bench.json', 'specification.json')   # placed in the session folder by the PC, from BENCH_DIR

# -- Pico-side SD mount boilerplate --------------------------------------------
_SD_MOUNT = """\
import os, time
from machine import SPI, Pin
import sdcard
_cs  = Pin(17, Pin.OUT, value=1)
_spi = SPI(0, baudrate=400_000, polarity=0, phase=0,
           sck=Pin(18), mosi=Pin(19), miso=Pin(16))
time.sleep_ms(250)
_sd  = sdcard.SDCard(_spi, _cs, baudrate=25_000_000)
os.mount(os.VfsFat(_sd), '/sd')
"""

# -- Pico-side scripts ---------------------------------------------------------

_LIST_SCRIPT = _SD_MOUNT + """\
try:
    for name in sorted(os.listdir('/sd/flights')):
        print(name)
finally:
    os.umount('/sd')
"""


def _transfer_script(flight_ids):
    return _SD_MOUNT + f"""\
import ubinascii
try:
    for fid in {flight_ids!r}:
        for fname in {REQUIRED_FILES + OPTIONAL_FILES!r}:
            path = '/sd/flights/' + fid + '/' + fname
            try:
                size = os.stat(path)[6]
                print('BEGIN_FILE ' + fid + '/' + fname + ' ' + str(size))
                with open(path, 'rb') as f:
                    while True:
                        chunk = f.read(192)
                        if not chunk:
                            break
                        print(ubinascii.b2a_base64(chunk).decode(), end='')
                print('END_FILE ' + fid + '/' + fname)
            except OSError as e:
                if fname in {REQUIRED_FILES!r}:
                    print('PICO_ERROR ' + fid + '/' + fname + ' ' + str(e))
finally:
    os.umount('/sd')
"""


def _decode_log_bin(raw):
    """Decode a binary log.bin into a CSV string."""
    lines = [_LOG_CSV_HEADER]
    for record in decode_records(raw):
        (t_ms,
         iqr, iqi, iqj, iqk, grv_acc, grv_lag,
         gyro_x, gyro_acc, gyro_lag,
         ang_err, ang_p, ang_i, ang_d, rate_sp,
         rate_err, rate_p, rate_i, rate_d, pid_out,
         m1, m2, m3, m4, dt_us, max_dt_us,
         cap1, cap2, cap3, cap4) = record
        lines.append(
            f"{t_ms},"
            f"{iqr:.5f},{iqi:.5f},{iqj:.5f},{iqk:.5f},{int(grv_acc)},{grv_lag:.2f},"
            f"{gyro_x:.2f},{int(gyro_acc)},{gyro_lag:.2f},"
            f"{ang_err:.2f},{ang_p:.2f},{ang_i:.2f},{ang_d:.2f},"
            f"{rate_sp:.2f},{rate_err:.2f},{rate_p:.2f},{rate_i:.2f},{rate_d:.2f},"
            f"{pid_out:.2f},{m1},{m2},{m3},{m4},{dt_us / US_PER_MS:.3f},{max_dt_us / US_PER_MS:.3f},"
            f"{capture_to_erpm(cap1)},{capture_to_erpm(cap2)},{capture_to_erpm(cap3)},{capture_to_erpm(cap4)}"
        )
    return "\n".join(lines) + "\n"


def _delete_script(flight_ids):
    return _SD_MOUNT + f"""\
try:
    for fid in {flight_ids!r}:
        base = '/sd/flights/' + fid
        try:
            for fname in os.listdir(base):
                try:
                    os.remove(base + '/' + fname)
                except OSError:
                    pass
        except OSError:
            pass
        try:
            os.rmdir(base)
            print('DELETED ' + fid)
        except OSError as e:
            print('DELETE_FAILED ' + fid + ' ' + str(e))
finally:
    os.umount('/sd')
"""


# -- mpremote runner -----------------------------------------------------------

def _run_on_pico(code, timeout=120):
    """Write code to a temp file and run it on the Pico via mpremote run."""
    with tempfile.NamedTemporaryFile(mode='w', suffix='.py', delete=False,
                                     encoding='utf-8') as tf:
        tf.write(code)
        tf_path = tf.name
    try:
        result = subprocess.run(
            [PYTHON, '-m', 'mpremote', 'connect', COM_PORT, 'run', tf_path],
            capture_output=True, text=True, timeout=timeout,
        )
    finally:
        os.unlink(tf_path)
    if result.returncode != 0:
        sys.exit(f"mpremote failed:\n{result.stderr.strip()}")
    return result.stdout


# -- Transfer output parser ----------------------------------------------------

def _parse_transfer(output):
    """Parse base64-encoded structured output from the transfer script.

    Returns (files, expected_sizes) where files maps 'fid/fname' -> bytes.
    """
    files = {}
    expected_sizes = {}
    current_key = None
    b64_lines = []

    for line in output.splitlines():
        if line.startswith('BEGIN_FILE '):
            _, key, size = line.split(' ', 2)
            current_key = key
            expected_sizes[key] = int(size)
            b64_lines = []
        elif line.startswith('END_FILE '):
            if current_key:
                files[current_key] = base64.b64decode(''.join(b64_lines))
            current_key = None
            b64_lines = []
        elif line.startswith('PICO_ERROR '):
            print(f"  {line}")
        elif current_key is not None:
            b64_lines.append(line.strip())

    return files, expected_sizes


# -- Core operations -----------------------------------------------------------

def list_remote():
    out = _run_on_pico(_LIST_SCRIPT)
    return sorted(line.strip() for line in out.splitlines() if line.strip())


def list_local():
    if not LOCAL_DIR.exists():
        return set()
    return {p.name for p in LOCAL_DIR.iterdir() if p.is_dir() and (p / 'log.csv').exists()}


def parse_meta(text):
    """key=value lines -> dict (values stay strings, except integers)."""
    meta = {}
    for line in text.splitlines():
        if '=' not in line:
            continue
        key, value = line.split('=', 1)
        value = value.strip()
        try:
            value = int(value)
        except ValueError:
            pass
        meta[key.strip()] = value
    return meta


def fold_device_meta(dest, meta_bytes):
    """Put the Pico's meta.txt into session.json's "device" section (creating session.json if absent)."""
    path = dest / MANIFEST_FILE
    manifest = json.loads(path.read_text(encoding='utf-8')) if path.exists() else {'session': dest.name}
    manifest['device'] = parse_meta(meta_bytes.decode('utf-8', errors='replace'))
    path.write_text(json.dumps(manifest, indent=2) + '\n', encoding='utf-8')


def place_bench_files(dest):
    """Copy the bench's own files from bench/ into the session folder, raw.

    The flight Pico never holds them: the run folder on the SD card has the vehicle's files only. A file already
    in the folder stays, so a session pulled again by hand keeps the bench files it was recorded with.
    """
    for name in BENCH_FILES:
        if not (dest / name).exists():
            shutil.copyfile(BENCH_DIR / name, dest / name)


def merge_encoder(dest):
    """Insert the wingman's encoder recording into log.csv (encoder_stream.merge_session) and record the outcome.

    session.json gets "encoder" (the recording's facts) on success, "record_failure" (why) otherwise. A session
    without a complete recording keeps its log.csv without ENC_ROLL: the analyser cannot judge it.
    """
    path = dest / MANIFEST_FILE
    manifest = json.loads(path.read_text(encoding='utf-8')) if path.exists() else {'session': dest.name}
    manifest.pop('record_failure', None)
    try:
        line_high_ticks_ms = manifest.get('device', {})['line_high_ticks_ms']
        manifest['encoder'] = encoder_stream.merge_session(dest, line_high_ticks_ms)
        print(f"  ENCODER  merged ENC_ROLL into {dest.name}/log.csv")
    except KeyError as e:
        manifest['record_failure'] = f"no {e} in the flight Pico's facts (meta.txt): it never raised the start line"
    except (OSError, ValueError) as e:
        manifest['record_failure'] = f"{type(e).__name__}: {e}"
    if 'record_failure' in manifest:
        print(f"  ENCODER  not merged: {manifest['record_failure']}")
    path.write_text(json.dumps(manifest, indent=2) + '\n', encoding='utf-8')


def fetch(new_ids, transfer_timeout=120):
    """Transfer files from SD to local. Returns (ok_ids, failed_ids)."""
    print(f"\nTransferring {len(new_ids)} run(s)...")
    output = _run_on_pico(_transfer_script(new_ids), timeout=transfer_timeout)
    files, expected = _parse_transfer(output)

    ok, failed = [], []
    for fid in new_ids:
        file_data = {}
        complete = True
        for fname in REQUIRED_FILES + OPTIONAL_FILES:
            key = f"{fid}/{fname}"
            data = files.get(key)
            if data is None:
                if fname in REQUIRED_FILES:
                    print(f"  MISSING  {key}")
                    complete = False
            elif len(data) != expected.get(key, -1):
                print(f"  MISMATCH {key}: expected {expected[key]}B got {len(data)}B")
                complete = False
            else:
                file_data[fname] = data

        if complete:
            dest = LOCAL_DIR / fid
            dest.mkdir(parents=True, exist_ok=True)
            for fname, data in file_data.items():
                if fname == 'log.bin':
                    (dest / 'log.csv').write_text(_decode_log_bin(data), encoding='utf-8')
                elif fname == 'meta.txt':
                    fold_device_meta(dest, data)
                else:
                    (dest / fname).write_bytes(data)
            place_bench_files(dest)
            merge_encoder(dest)
            ok.append(fid)
            print(f"  OK   {fid}")
        else:
            failed.append(fid)
            print(f"  FAIL {fid}")

    return ok, failed


def delete_from_sd(ok_ids):
    print(f"\nDeleting {len(ok_ids)} run(s) from SD card...")
    out = _run_on_pico(_delete_script(ok_ids))
    for line in out.splitlines():
        if line.startswith('DELETED '):
            print(f"  deleted {line[8:]}")
        elif line.startswith('DELETE_FAILED '):
            print(f"  WARNING: {line}")


# -- Main ----------------------------------------------------------------------

def main():
    erase_leftovers = '--erase' in sys.argv
    only_session = None
    if '--session' in sys.argv:
        i = sys.argv.index('--session')
        if i + 1 >= len(sys.argv):
            sys.exit("--session needs a name")
        only_session = sys.argv[i + 1]

    print(f"Connecting to Pico on {COM_PORT} -- listing SD card...")
    remote = list_remote()
    local  = list_local()
    new_ids = sorted(set(remote) - local)
    if only_session is not None:
        if only_session not in remote:
            sys.exit(f"Session {only_session} is not on the SD card.")
        new_ids = [only_session]

    print(f"  SD card : {len(remote)} run(s)  |  local: {len(local)} run(s)")

    if not new_ids:
        print("Nothing new to pull.")
        return

    print(f"\nNew ({len(new_ids)}):")
    for fid in new_ids:
        print(f"  {fid}")

    transfer_timeout = max(120, len(new_ids) * 30)  # 30s per run; SD now truncated to actual data
    ok_ids, failed_ids = fetch(new_ids, transfer_timeout=transfer_timeout)

    if ok_ids:
        delete_from_sd(ok_ids)

    print(f"\nDone: {len(ok_ids)} pulled, {len(failed_ids)} failed.")
    if failed_ids:
        if erase_leftovers:
            print(f"\nErasing {len(failed_ids)} leftover(s) from SD card...")
            delete_from_sd(failed_ids)
        else:
            print("Failed runs remain on SD card:")
            for fid in failed_ids:
                print(f"  {fid}")
            print("  (re-run with --erase to delete them)")
        sys.exit(f"Pull failed for {len(failed_ids)} run(s): {', '.join(failed_ids)}")


if __name__ == '__main__':
    main()

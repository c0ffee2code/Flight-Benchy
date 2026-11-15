"""
pico_run.py -- hard-reset the Pico, then run one script on it with mpremote run.

Run from project root:
  python pipelines/flight-runner/scripts/pico_run.py <script.py>

Every script that arms the motors needs a fresh interpreter: in one reused from
an earlier `mpremote run`, every bidirectional DShot capture reads zero and
arming never completes. Output streams through; the exit code is mpremote's.
"""
import subprocess
import sys

import deploy


def main():
    if len(sys.argv) != 2:
        sys.exit("Usage: pico_run.py <script.py>")
    if not deploy.hard_reset():
        sys.exit("Hard reset failed.")
    result = subprocess.run([deploy.PYTHON, "-m", "mpremote", "connect", deploy.COM_PORT, "run", sys.argv[1]])
    sys.exit(result.returncode)


if __name__ == "__main__":
    main()

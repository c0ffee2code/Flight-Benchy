# Run Flight

Runs a complete flight from the PC: tests, config check, names the session, deploys
config + session name (hard reset), resets position, runs the flight, pulls the SD
session, and analyses it. The DShot bench's run flow is the reference: the Pico
reports facts (console `Outcome:` line, `meta.txt`), the PC records and judges.

## Steps

1. Run:
   ```
   python pipelines/flight-runner/run.py
   ```
   Parse the last stdout line as JSON. On `failed`: report `stage`, `rig_state`, `run_id`
   and `error_summary`. If `run_id` is set, `test_runs/flights/<run_id>/session.json`
   (outcome, start_failure, device facts) and `run.log` (the Pico's console) hold the
   facts -- read them before interpreting. Stop.

2. On `completed`: read `session.json`, `gate.json`, `verdict.json`, and `diagnose.json`
   from `test_runs/flights/<run_id>/` (analysis files under `analysis/`) and present your
   interpretation to the user.

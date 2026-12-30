# Run Flight

Runs a complete flight from the PC: tests, config check, names the session, checks the
wingman is connected, deploys the vehicle files + session name (hard reset), runs the preflight sweep
(each motor pushes its end down; the PC checks the IMU against the wingman's encoder),
runs the flight with the wingman recording the encoder, pulls the SD session, merges the
encoder into log.csv, and analyses it. A `preflight` failure means the bench did not pass
its sign and motor-mapping checks: read `preflight.json` in the session folder. The DShot bench's run flow is the reference: the Pico
reports facts (console `Outcome:` line, `meta.txt`), the PC records and judges.

## Steps

1. Run:
   ```
   python bench/flight-runner/run.py
   ```
   Parse the last stdout line as JSON. On `failed`: report `stage`, `rig_state`, `run_id`
   and `error_summary`. If `run_id` is set, `bench/test_runs/flights/<run_id>/session.json`
   (outcome, start_failure, device facts) and `run.log` (the Pico's console) hold the
   facts -- read them before interpreting. Stop.

2. On `completed`: read `session.json`, `gate.json`, `verdict.json`, and `diagnose.json`
   from `bench/test_runs/flights/<run_id>/` (analysis files under `analysis/`) and present your
   interpretation to the user.

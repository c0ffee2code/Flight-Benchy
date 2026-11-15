# Flight Summary: 2026-06-30_21-46-00

## Run Identity

| Field | Value |
|-------|-------|
| Flight ID | 2026-06-30_21-46-00 |
| Duration | 119.9 s |
| Samples | 1350 |
| Start angle | 50.5 deg |
| Standard start | YES |

## Config Snapshot

| Parameter | Value |
|-----------|-------|
| angle_pid | kp=3.5, ki=0.1, kd=0.65, iterm_limit=5.0 |
| rate_pid | kp=0.5, ki=0.0, kd=0.009, iterm_limit=50.0 |
| motor | base=600.0, min=90.0, max=900.0 |
| feedforward_actuator_lag_ms | 6.3 |
| angle_report | game_rotation_vector @ 100 Hz |
| rate_report | calibrated_gyroscope @ 300 Hz |

---

## KPI Scorecard

| Metric | Value | Level |
|--------|-------|-------|
| Reached setpoint | YES | - |
| T->SP (s) | 4.2 | good |
| Rise time 10-90% (s) | 7.2 | - |
| Overshoot (% of step) | 17.6% | good |
| Damping ratio zeta | 0.484 | - |
| Settling time T_s (s) | 10.2 | excellent |
| Hold duration (s) | 109.7 | excellent |
| HoldMAE_s (deg), post-settle | 2.87 | good |

## Sample Rate

| Metric | Value |
|--------|-------|
| Nominal Hz | 15.0 |
| Achieved Hz | 11.3 |
| Mean dt (ms) | 88.9 |
| Median dt (ms) | 87.0 |
| dt_p99 (ms) | 118.0 |
| dt_max (ms) | 120.0 |

## Cycle Timing (inner loop)

| Metric | Value |
|--------|-------|
| Nominal inner period (ms) | 3.33 |
| DT_MS mean / p99 / max (ms) | 4.4 / 7.0 / 31.0 |
| MAX_DT_MS mean / p99 / max (ms) | 7.0 / 30.0 / 31.0 |
| Spikes >2x nominal | 273 (20.2%) |
| Median spike interval (ms) | 434 |

## Sensor Health (IMU vs ENC, whole-run)

| Metric | Value |
|--------|-------|
| MAE overall (deg) | 0.41 |
| MAE fast motion (deg) | 0.57 |
| MAE slow motion (deg) | 0.37 |
| Bias IMU-ENC (deg) | 0.18 |

## Hold Tracking (from T_s, confirmed hold)

| Metric | Value |
|--------|-------|
| Hold bias (deg, signed) | -2.39 |
| Hold std (deg) | 2.58 |
| Hold P95 error (deg) | 7.29 |
| Hold max error (deg) | 8.88 |
| FFT dominant freq (Hz) | 0.091 |

## Approach Tracking (T->SP to T_s)

| Metric | Value |
|--------|-------|
| Approach bias (deg, signed) | +8.64 |
| Approach std (deg) | 2.72 |
| Approach P95 error (deg) | 13.62 |
| Approach max error (deg) | 13.97 |
| Pearson r (approach) | 0.9910 |
| Approach duration (s) | 5.8 |

## Control Effort (from T_s, confirmed hold)

| Metric | Value |
|--------|-------|
| Mean throttle avg M1+M2 | 600.0 |
| Saturation upper % (>= throttle_max) | 0.0 |
| Saturation lower % (<= throttle_min) | 0.0 |
| RMS dM1/dt (throttle/s) | 106.1 |
| RMS dM2/dt (throttle/s) | 106.1 |
| ANG_I mean (hold, deg/s) | -0.43 |
| M2-M1 mean (hold, throttle) | -8.3 |
| I-term sign vs dM | N/A (P-term dominant) |

## Inner Loop (from T_s, confirmed hold)

| Metric | Value |
|--------|-------|
| Rate tracking RMS (deg/s) | 15.59 |

## Windup (whole-run)

| Metric | Value |
|--------|-------|
| Angle windup events | 0 |
| Rate windup events | 0 |

### Plots

- `test_runs/flights/2026-06-30_21-46-00/analysis/01_timeseries.png` -- full time-series (angle, rate, PID terms, motors)
- `test_runs/flights/2026-06-30_21-46-00/analysis/02_step_response.png` -- full run milestones + transient zoom
- `test_runs/flights/2026-06-30_21-46-00/analysis/03_spectrum.png` -- PSD of hold-window error (omitted if no settled hold)
- `test_runs/flights/2026-06-30_21-46-00/analysis/04_hold_error_distribution.png` -- hold-error histogram (omitted if no settled hold)
- `test_runs/flights/2026-06-30_21-46-00/analysis/05_phase_portrait.png` -- phase portrait, time-coloured trajectory
- `test_runs/flights/2026-06-30_21-46-00/analysis/06_cycle_timing.png` -- cycle timing (MAX_DT_MS time series + DT_MS distribution)

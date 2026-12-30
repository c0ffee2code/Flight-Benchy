# DR-006: Feedforward for IMU Lag Compensation

## Status

Accepted

## Context

The 225s test run (2026-02-15_19-56-03) with BNO085 game rotation vector as PID input revealed a persistent limit cycle: MAE 19.9°, encoder range 109.8°, oscillation at 0.10 Hz.

Root cause: the BNO085 game rotation vector introduces ~60ms of latency (sensor fusion processing + I2C transport). The PID controller sees where the lever *was*, not where it *is*. By the time motor thrust changes (additional ~20ms ESC response), the lever has moved further — the controller is always chasing.

## Decision

Apply feedforward by predicting the current angle from the angular rate:

```python
angular_rate = (imu_roll - prev_imu_roll) / dt   # deg/s
feedforward_roll = imu_roll + angular_rate * LEAD_TIME_S
```

- `FEEDFORWARD_LEAD_MS = 60` — see latency breakdown below. Tunable.
- Angular rate is computed from consecutive game rotation vector roll readings. The BNO085's internal fusion filter already smooths high-frequency noise, making this numerical derivative reasonably clean.
- The feedforward-corrected roll is fed to `pid.compute()` instead of the raw IMU roll.

### Latency budget and FEEDFORWARD_LEAD_MS rationale

The dominant source of lag is the BNO085's on-chip sensor fusion processor (Hillcrest Labs ARVR stabilization filter). It combines accelerometer, gyroscope, and magnetometer through a Kalman-like filter before outputting the fused game rotation vector quaternion. This introduces significant group delay.

| Source | Estimate |
|--------|----------|
| BNO085 fusion filter (game RV) | ~50–60ms |
| I2C transport + MicroPython overhead | ~2ms |
| **Total IMU lag** | **~60ms** |

Motor/ESC response (~20ms) is a separate, additive delay not included in the initial value. It can be added later by increasing `FEEDFORWARD_LEAD_MS` to ~80 if testing shows benefit.

This is also why M4's raw gyroscope inner loop should help — raw gyro readings bypass the fusion filter entirely, reducing latency to just sensor sampling + I2C (~1–2ms).

## Telemetry Interpretation

The CSV format is unchanged. Column semantics:

| Column | With feedforward | Without feedforward |
|--------|-----------------|---------------------|
| IMU_Q* | Raw IMU quaternion (lagged) | Raw IMU quaternion |
| ERR | feedforward roll (what PID sees) | Raw IMU roll |

Raw IMU roll is recoverable from the IMU quaternion columns: `degrees(2 * atan2(IMU_QI, IMU_QR))`. The analyser plots both raw IMU and feedforward roll when feedforward is active.

Config gains a `feedforward.lead_ms` field.

## Relationship to PID D-term

Feedforward and the D-term are complementary:
- **Feedforward** shifts the operating point forward in time — the PID "sees" a corrected angle closer to ground truth.
- **D-term** dampens oscillation around that corrected position.

## Relationship to M4 Cascaded PID

M4 adds an inner rate loop using raw gyroscope data (not fused quaternion). The inner loop's gyro feedback is nearly instantaneous, which inherently reduces the lag problem. When M4 is implemented, feedforward may become unnecessary or need re-tuning. This approach is a simpler intervention to test before the full cascaded architecture.

## Consequences

- **Positive:** Reduced phase lag should shrink the limit cycle amplitude and improve tracking.
- **Positive:** Zero architecture change — three lines in the hot loop, fully reversible.
- **Negative:** Numerical differentiation amplifies noise. The game rotation vector's built-in smoothing mitigates this, but aggressive lead times may cause jitter.
- **Negative:** `FEEDFORWARD_LEAD_MS` is a tuning parameter that depends on the specific IMU configuration and may need adjustment if `IMU_REPORT_HZ` changes.

## Amendment — 2026-02-20: Re-enabled for M4 outer loop; rate estimate source changed

### Status: Active — `FEEDFORWARD_LEAD_MS = 10`

Was disabled (`FEEDFORWARD_LEAD_MS = 0`) during M4 commissioning to isolate gain behaviour. Re-enabled after baseline was validated (1.12° MAE, no drift). GRV has ~10ms filter group delay, so 10ms is the starting value.

### Rate estimate: GRV finite difference → live calibrated gyro

The original formula used consecutive GRV roll readings to estimate angular rate:
```
angular_rate = (imu_roll - prev_imu_roll) / outer_dt
feedforward_roll = imu_roll + angular_rate * feedforward_lead_s
```
This is doubly lagged: GRV is already ~10ms stale, and the finite difference smears it over a 20ms window.

**New formula** uses `gyro_x` (calibrated gyroscope, ~1–2ms latency) which is already computed every inner cycle and available in the outer loop scope:
```
feedforward_roll = imu_roll + gyro_x * feedforward_lead_s
```
This removes the `prev_imu_roll` variable entirely and gives a more accurate, timely rate estimate for the extrapolation. The prediction is now: "GRV says the lever was at `imu_roll` ~10ms ago; gyro says it is moving at `gyro_x` deg/s now; therefore it is at approximately `imu_roll + gyro_x * 0.010` right now."

### What to watch in telemetry

- `ANG_P` column tracks `feedforward_roll × kp` — should show sharper response to disturbances vs FEEDFORWARD_LEAD_MS=0 baseline
- If `ANG_P` oscillates at high frequency with prediction active, reduce `FEEDFORWARD_LEAD_MS` (gyro noise amplification)
- Sensible range for GRV outer loop: 5–20ms. Beyond 20ms risks chasing a noisy extrapolation.

### Sweep results (2026-02-21, disturbance runs with manual lever pokes)

| FEEDFORWARD_LEAD_MS | MAE overall | MAE fast motion | Osc freq | Instability |
|---|---|---|---|---|
| 0 | 1.12° (undisturbed) | — | 0.01 Hz | none |
| 10 | 2.98° | 4.88° | 0.28 Hz | none |
| 15 | **2.47°** | **3.71°** | 0.21 Hz | none |

15ms outperforms 10ms on every metric (−17% MAE overall, −24% fast motion MAE). No gyro noise amplification visible in `ANG_P` at 15ms — `ANG_P` subplot stays smooth through hard pokes. Current value: `FEEDFORWARD_LEAD_MS = 15`. Next candidate: 20ms.

## Amendment — 2026-06-30: Lead split into measured sensor lag + fixed actuator lag

### Status: Active — `feedforward.actuator_lag_ms = 6.3` (seed, pending sweep)

Since the original sweep, telemetry gained a per-cycle measured lag field (`GRV_LAG_MS`/`GYRO_LAG_MS`, added alongside IMU accuracy — see telemetry commit history). This is the BNO08X's own SH-2 sensor report delay field, not a value we derive. Until now it was logged but unused; `feedforward.lead_ms` stayed a single fixed config constant.

**What the delay field actually measures.** Per the BNO08x Datasheet (v1.17) **S1.3.5.3 "Timestamping"**, p.28: *"The sensor report delay field allows an accurate timestamp to be formed in the host application. Delay measures the time delta from the sensor interrupt to the timebase reference."* The worked example on p.28–29 shows the host reconstructing a per-report sample timestamp as `T_host − base_delta + report_delay`. This is a stronger claim than "I2C transport jitter" (our working assumption when the field was first logged) — the chip intends this field to let the host recover when the sample was actually taken, not merely to account for SHTP batching artifacts. The driver (`bno08x.py`, `_process_report`) applies this formula uniformly to all reports in the accelerometer-through-rotation-vector range, GRV included, and `flight.py` exposes it per-cycle as `grv_lag_ms = bno_start_diff(host_ts_ms) − sensor_ts_ms`.

**Empirical cross-check against the original budget.** A representative flight (`2026-06-28_19-41-56`, 1353 samples) showed `grv_lag_ms` mean 5.7ms, median 5.6ms, p90 7.3ms — well below the `lead_ms=12` value the system had converged to through tuning. If the delay field captures the full sensor-side latency as the datasheet states, that ~6.3ms gap isn't unaccounted-for: it's consistent with the ESC/motor response delay flagged back in the original Context section (and explicitly left out of the initial 60ms budget) as a separate, additive, and never-measured term. The IMU has no way to see actuator delay; it was always going to show up as residual in whatever fixed `lead_ms` empirical tuning converged to.

### New formula: adaptive sensor term + fixed actuator term

```
lead_s = (grv_lag_ms / 1000.0) + actuator_lag_s
feedforward_roll = imu_roll + ff_sign * gyro_x * lead_s
```

`grv_lag_ms` is passed into `ControlCore.step()` per outer-loop cycle (measured, varies ~3–20ms with transport jitter — a constant could never track this). `actuator_lag_s` remains a fixed config value (`feedforward.actuator_lag_ms`), since ESC/motor response time is not observable from the IMU and has never been directly measured (would need the DR-007 thrust bench with RPM/step-response data). Seeded at **6.3ms** (the residual above), pending a proper sweep.

Config's `feedforward.lead_ms` is retired; replaced by `feedforward.actuator_lag_ms`.

### Validation flight (2026-06-30_21-46-00, unswept seed value)

Single hardware run after deploying the new formula, before any sweep of `actuator_lag_ms`: T→SP 4.2s, settling time 10.2s, overshoot 17.6%, damping ratio 0.48, HoldMAE 2.87°, gate PASS, all sign/direction invariants PASS (`feedforward-direction` reconstructs per-row from `fd.grv_lag_ms + actuator_lag_ms` now, not a fixed constant). Consistent with the kd=0.65 baseline on overshoot/damping; settling time noticeably faster than the prior confirmed baseline (17–26s), though this is one run and the project has documented run-to-run wire-harness variability (see IDEA-003) — not a confirmed improvement yet.

### Next step

Sweep `actuator_lag_ms` around the 6.3ms seed via the tune-config skill to find the closed-loop optimum, the same way the original `lead_ms` sweep worked in 2026-02-21.

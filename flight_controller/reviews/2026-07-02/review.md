---
title: Cascaded Control Loop Follow-up Review
date: 2026-07-02
reviewer: Claude Fable 5 (Anthropic) — via Claude Code
review_type: follow-up to REVIEW-2026-06-10 — resolution verification + re-review of code added since
scope: src/flight.py, src/core/{control,pid,mixer}.py, src/ui.py, src/telemetry/recorder.py,
  tests/, pipelines/flight-analyser/scripts/invariants.py, DR-006 amendment (uncommitted),
  driver contract boundaries (BNO085 post-submodule-update, DShot MotorThrottleGroup)
evidence_runs: 2026-06-30_21-46-00 (primary), 2026-06-23_21-59-35 and 2026-06-28_19-41-56
  (F1 chatter bracket), 5-run series 2026-06-07..2026-06-30 (delivery-rate trend)
verification_tool: tmp/check_followup_2026-07-02.py (reproduces every number in this document)
status: proposed
---

# REVIEW-2026-07-02 — Follow-up Control Path Review

**Relationship to REVIEW-2026-06-10:** that review found the bugs; `reviews/2026-06-10/resolutions.md`
records the fixes. This review does three things: (1) verifies each claimed resolution against the
code and telemetry that actually exist today, (2) reviews the substantial new code added since
(ControlCore, runtime fuses, signs-in-config, the DR-006 measured-lag feedforward — the last of
these uncommitted at review time), and (3) re-prioritizes what remains. Finding IDs here are G1–G12;
original F/QA numbers refer to the 2026-06-10 review.

**Verdict in one paragraph:** The Phase 1/1.5/2.5 work is real and mostly excellent — the F1 fix is
empirically confirmed (approach D-term chatter down 7x, rate-setpoint sign-flapping down 20x), the
SIL suite genuinely covers the load-bearing signs, the fuses work and one of them is validated by
this review's offline reconstruction. But the follow-up found the same disease in a new organ:
**the outer loop's dt is once again wrong — not by arithmetic this time, but by assumption.**
`outer_period_s` is computed correctly for nominal 300 Hz, while the sensor actually delivers
225–258 Hz (drifting downward as the loop gained per-cycle work), so the effective angle kd is
currently ~1.33x config and ki ~0.75x — a larger, run-varying version of the F2 error the project
just fixed. Compounding it, the F2 gain translation documented in resolutions.md never actually
landed in config. And the brand-new measured-lag feedforward (DR-006 amendment) rests on an
instrument — RMS vs encoder — that this review shows has no resolving power at the relevant
magnitudes and flips its preferred sign depending on the analysis window. None of this makes the
bench unsafe; all of it makes the books wrong, again, in the exact way the project keeps promising
itself it will stop tolerating.

---

## Part 1 — Verification of REVIEW-2026-06-10 resolutions

Each resolution claim in `reviews/2026-06-10/resolutions.md` was checked against current source
and, where possible, against telemetry. Statuses: **VERIFIED** (fix present and works),
**VERIFIED WITH RESIDUE** (fix present, gap remains — see the G finding),
**NOT AS DOCUMENTED** (record disagrees with reality).

| Original | Status | Evidence / residue |
|---|---|---|
| F1 feedforward sign | **VERIFIED** — and empirically confirmed | Approach `\|ANG_D\|` mean 38.4 -> 5.0, RATE_SP sign-flip rate 40.7% -> 5.3% -> 1.8% across the 06-23 / 06-28 / 06-30 bracket. The predicted chatter reduction happened. The deferred A/B/C flight is now moot for the *sign* — but not for the *magnitude* (see G2). |
| F2 outer_dt float division | **NOT AS DOCUMENTED** | Code fix is present (`control.py:46`, locked by `test_outer_period_float_division`). But the documented compensating config translation (ki 0.10->0.09, kd 0.65->0.722) **never landed**: `git log -S'0.722' -- src/config.json` is empty, and every run snapshot from 06-17 onward flew ki=0.10, kd=0.65. See G9. Also superseded by G1: the corrected arithmetic assumes a delivery rate the sensor does not achieve. |
| F3 shutdown ordering | **VERIFIED WITH RESIDUE** | `finally` stops motors first, telemetry close isolated, LED after motor stop — all present, plus the 6fd7348 hardening (stop() wrapped, sd_sink closed if init raced). Residues: crash path still does SD I/O before motor stop (G5); the LED fix introduced a regression — blue clobbers red on the crash path (G4). |
| F4 abort path | **RESOLVED BY DECISION** | Docstring corrected; power-cut model documented as intentional. Consistent. F15 (prespin abort) is implicitly closed by the same decision. |
| F5 staleness watchdog | **VERIFIED WITH RESIDUE** | `FuseImuStaleness` present; the 6fd7348 blind-spot fix (non-gyro packets keeping `update_sensors() > 0`) is correct — both continue paths now call `check()`. Time-base verified consistent: driver `host_ts` is `ticks_ms()` captured per packet. Residue: the fuse watches **gyro only** — a dead GRV feed leaves the outer loop on a frozen quaternion indefinitely (G6). |
| F5b envelope protection | **CLOSED BY DESIGN DECISION** | Documented rationale (telemetry-only sensor must not gain motor authority). Internally consistent; not re-litigated. |
| F6c ki=0 integrator | **VERIFIED** | `pid.py:26` guard + test. |
| F7-min range assertion | **VERIFIED** | `assert_motor_range` in ControlCore init, unit-tested, passes current config exactly (600 +/- 300 = [300, 900] within [90, 900]) — still zero margin, still by numeric coincidence, but now a config error instead of a silent clip. |
| QA-Fuse runtime fuses | **VERIFIED** — pending validation now done | Both fuses installed and called on outer ticks. This review performed the offline validation resolutions.md flagged as pending: on run 2026-06-30 the coherence accumulator stays negative throughout (final −1593, max −4.6; trip is +300) and the control-direction fuse sees essentially zero saturation post-F1 (1 of 1350 rows), so neither constant risks a spurious trip on the current flight profile. New design gap found in the coherence fuse: G7. |
| QA-I invariants gate | **VERIFIED WITH RESIDUE** | 11 checks live, wired before verdict, FAIL blocks scoring. Residues: the `gyro-rate-sign` sample_every=20 unreliability (backlog item from resolutions) is still open — it passed at −0.68 on 06-30 but the structural problem stands; `feedforward-direction` has a deeper problem (G2); expected signs are hardcoded rather than read from `vehicle.signs` (G10). |
| QA-R/SIM/MUT/U/F2 SIL suite | **VERIFIED** | 25/25 green on this machine (0.08 s). Mutation tests genuinely kill each load-bearing sign — plant model derived independently of ControlCore, so paired errors cannot cancel. pytest gate confirmed as Step 1 of `flight-runner/run.py`. This is the strongest single artifact produced since the review. |
| F16 telemetry flags | **PARTIALLY DONE** (was Phase 3+) | GRV/gyro accuracy and per-report lag are now logged per record (`"<I20fHHHHHH"`, 96 B). Saturation/clip flags still absent. The accuracy fields are logged but still not *acted on* — the `enable_imu_reports` TODO (no accuracy gate before arming) remains open. |
| F13 LED comment | **STILL OPEN** | `ui.py:10` and the `set_led` docstring still say active HIGH / "pass 1 to turn on" while the code writes `led.value(not r)`. |
| F8, F9, F10, F11, F12, F6a/b, F7-full | **OPEN** | As recorded. Re-prioritized in Part 3 — F8 is no longer cosmetic (see G1). |

---

## Part 2 — New findings (G1–G12, in fix-priority order)

### G1. `outer_period_s` assumes a delivery rate the sensor does not achieve — effective angle gains are ~33% off and drift with loop load

**Severity: HIGH (gain calibration — the F2 class, larger and variable) | Location: `control.py:45-46` + `flight.py` loop | Effort: small code change + conscious re-baseline**

The F2 fix made `outer_period_s = outer_ticks / rate_hz` arithmetically exact — **for the nominal
rate**. But the inner loop is data-driven: `step()` runs once per *delivered* gyro sample, and the
outer tick fires every 3rd delivered sample. Measured delivery (total cycles / wall time, from
DT_MS-bearing telemetry):

| Run | Mean cycle | Actual rate | True outer period | Effective angle kd | Effective angle ki |
|---|---|---|---|---|---|
| 2026-06-07 | 3.88 ms | 258 Hz | 11.6 ms | x1.16 | x0.86 |
| 2026-06-17 | 3.89 ms | 257 Hz | 11.7 ms | x1.17 | x0.86 |
| 2026-06-23 | 4.26 ms | 235 Hz | 12.8 ms | x1.28 | x0.78 |
| 2026-06-28 | 4.43 ms | 225 Hz | 13.3 ms | x1.33 | x0.75 |
| 2026-06-30 | 4.44 ms | 225 Hz | 13.3 ms | x1.33 | x0.75 |

Three separate consequences:

1. **The angle PID's dt is wrong by 16–33%, in the same direction F2 was, and it varies run to
   run.** Config kd=0.65 currently behaves as ~0.86; ki=0.10 as ~0.075. Every tuning conclusion
   drawn since the 300 Hz migration is calibrated against a moving target.
2. **The trend is monotonic with per-cycle work.** Delivery fell from 258 to 225 Hz across June —
   exactly the period in which the telemetry record grew (76 -> 96 bytes, 27-arg `record()` call,
   accuracy + lag fields) and the fuses were added to the loop. The loop is compute-bound, not
   sensor-bound: nominal "300 Hz" has been fiction for some time, and every future feature will
   quietly re-tune the angle loop via this coupling.
3. **The loop-timing invariant cannot see it** because DT_MS is integer milliseconds: the median
   of a distribution centered at 4.4 ms quantizes to exactly 4, which sits inside the [2.7, 4.0]
   PASS band. F8 (microsecond dt) is what gives that invariant teeth — this is why F8 moves from
   "cosmetic" to "do next" (Part 3).

**Fix (do together, one session):**
- Inner loop already uses measured dt. Make the outer loop do the same: accumulate the measured
  `dt_s` of the cycles since the last outer tick and pass that sum to `angle_pid.compute()`
  instead of the fixed `outer_period_s`. (Keep `outer_period_s` only if something else needs a
  nominal constant; nothing should.)
- Do F8 at the same time (`ticks_us`-based dt) so both loops integrate honest time and the
  invariant median check regains resolution.
- Then a conscious re-baseline: current closed-loop behavior is *good* (T_s 10.2 s on 06-30 is the
  best settling on record) — the point is not that the gains are bad, it is that config must mean
  what it says before the next tuning campaign. Expect config kd to land near 0.85 and ki near
  0.075 to preserve today's behavior; record the translation in the tuning log **and verify the
  config diff actually ships this time** (see G9).
- Separately worth 30 minutes: determine *where* the 4.4 ms goes (BNO delivery ceiling vs loop
  compute). Toggle: run with telemetry `sample_every` huge (minimal record work) and compare mean
  cycle time. If the loop is the bottleneck, the "rate loop frequency" config value should be
  re-declared to what the hardware actually sustains.

### G2. The feedforward instrument has no resolving power — and the DR-006 "actuator residual" decomposition is not supported by it

**Severity: MEDIUM-HIGH (instrument validity; blocks the planned actuator_lag sweep) | Location: `invariants.py::_check_feedforward_direction`, DR-006 amendment | Effort: small (invariant), one flight session (the decision)**

The DR-006 amendment (uncommitted) replaces fixed `lead_ms=12` with measured per-cycle
`grv_lag_ms` + fixed `actuator_lag_ms=6.3`, justified by the residual between the empirically
tuned 12 ms and the measured mean sensor lag 5.7 ms. Three problems, in increasing severity:

**(a) The invariant now passed by 0.0001 deg.** On 06-30: no-FF RMS 0.7094 vs code-sign 0.7093.
That is not a PASS, it is a coin flip; wire-harness variation between runs is orders of magnitude
larger. The check will flap across runs and erode trust in the gate. It needs a deadband (only
WARN if code sign is worse by some margin, e.g. 2%) — or better, see (c).

**(b) Folding `actuator_lag_ms` into the invariant makes it measure the wrong thing.** The
actuator term deliberately extrapolates *past* the present moment to compensate downstream lag —
so the correct expectation is that the estimate *leads* the encoder-now, i.e. gets *worse* by the
RMS-vs-encoder-now metric as actuator_lag grows. The whole-run sweep confirms: RMS is minimized
at extra ~2–4 ms and rises monotonically through 6.3 ms and beyond. The planned actuator_lag
sweep upward would push a correctly-functioning feedforward into WARN. The invariant should test
the *sensor-side* estimate only (`lead = grv_lag_ms` alone, no actuator term); the actuator term
is a control-loop design parameter whose instrument is closed-loop KPIs, not estimate RMS.

**(c) The instrument's verdict depends on the analysis window — which means it has no verdict.**
On 06-30, restricted to fast motion (|gyro| > 10 deg/s, n=91, the only samples where lead matters):

| Variant | Whole-run RMS | Fast-motion RMS |
|---|---|---|
| no-FF | 0.7094 | 1.0980 |
| code(-), grv_lag+6.3 | 0.7093 | **1.1454** (worst) |
| flip(+), grv_lag+6.3 | 0.7165 | **1.0818** (best) |
| grv-lag-only(-) | 0.7091 | 1.1227 |

The whole-run window prefers the code sign; the fast-motion window prefers the *flipped* sign, and
even the pure sensor-lag correction is worse than no-FF there. This does **not** mean the sign
analysis is wrong (the closed-loop chatter data in Part 1/F1 is decisive about the sign's effect
on the *loop*). It means RMS-vs-encoder at 88 ms decimated samples cannot resolve effects at the
0.01–0.07 deg level, and the apparent preferences are artifacts of what dominates each window
(hold-phase bias vs transient dynamics vs point-sampling aliasing). Consequences:

- The 6.3 ms "actuator residual" derivation in DR-006 stands on this instrument and therefore
  should be treated as a seed with error bars of the same size as itself. Note also a specific
  unmodeled term: the GRV used at an outer tick is up to 2 gyro periods old *beyond* its measured
  transport lag (`now − grv.host_ts_ms` is never added, and outer ticks are not synchronized to
  GRV arrivals) — mean ~3–4 ms at current rates, i.e. **more than half of the attributed
  "actuator" residual may simply be GRV aging**. If the per-cycle lag path stays, add the aging
  term (host_ts is already in hand); it is measured, not estimated, unlike actuator lag.
- The A/B/C closed-loop session the original review demanded — and which the F1 resolution
  explicitly deferred *because* the invariant "already computes this" — is back to being the only
  decisive instrument, now for the *lead magnitude* question: current formula vs grv-lag-only vs
  no-FF, >= 3 runs per arm, judged on T_s / overshoot / HoldMAE / approach ANG_D. Run it before
  sweeping `actuator_lag_ms`; a sweep on top of an unvalidated decomposition just tunes a lumped
  constant with extra steps.

### G3. Per-cycle measured lag injects a new noise path into the D-term

**Severity: MEDIUM | Location: `control.py:115-116` | Effort: small**

`grv_lag_ms` jitters cycle to cycle (p10–p90: 4.0–7.4 ms; max 32.9 ms) because it measures
transport scheduling, not a physical constant. It now sits inside `ang_err`, so the angle D-term
differentiates it: `d(ang_err)/dt` picks up `gyro_x * d(lead)/dt`. During approach (gyro ~50
deg/s), a 3 ms tick-to-tick lag swing produces ~0.15 deg steps in ang_err — ~10 deg/s spikes in
ANG_D at kd=0.65/10 ms. Worse, the lag *spikes* (33 ms max) coincide with GC/SD stalls — the
extrapolation horizon is longest exactly when the gyro sample is stalest, injecting a ~4x-nominal
lead multiplied by whatever the gyro read at the stall boundary.

The physical quantity being tracked (I2C transport latency) is quasi-static; the jitter is
measurement noise. Fix: smooth it — a slow EMA (time constant ~1 s) on `grv_lag_ms` inside
ControlCore, and/or clamp `lead_s` to a sane ceiling (e.g. p95 ~ 10 ms + actuator). This keeps
DR-006's adaptivity to real drift while removing the per-tick jitter from the D path. (Post-F1
approach ANG_D on 06-30 — mean 5.3, p95 17.7 — is slightly *above* the 06-28 fixed-lead run's
5.0/14.9; single-run evidence, but consistent with this mechanism. The A/B/C session in G2 can
carry a fourth arm: measured-smoothed.)

### G4. Crash LED regression: the `finally` block overwrites red with blue

**Severity: MEDIUM (operator signal — regression introduced by the F3 fix) | Location: `flight.py:325-341` | Effort: 2 lines**

The except branch sets the red error LED, then `finally` runs `set_led(b=1)` unconditionally —
on the crash path the red indication survives for roughly the duration of `motors.stop()` and is
then replaced by blue, the color the project defines as "idle / ready to arm". An operator who
looks up after a bang sees the normal end-of-run color. Before the F3 reordering, blue was set
only on the clean path; making it truthful about motors accidentally made it untruthful about
errors. Fix: track a failed flag (or set blue only when no exception is in flight) so the crash
path ends red. Since blue additionally means "SD finalize still running" (end_session runs after),
a distinct finalizing state remains worth considering — but red-after-crash is the non-negotiable
part.

### G5. Crash path still performs SD I/O before motors stop

**Severity: MEDIUM (F3 residue) | Location: `flight.py:325-329` | Effort: 1 line**

`except -> write_crash_log(e) -> raise -> finally -> motors.stop()`. The crash log write targets
the same SD card whose failure is the most likely crash cause; it swallows its own exceptions but
can still *block* for card-timeout durations while motors hold the last commanded differential
(Core 1 refreshing at 1 kHz). The original review flagged this exact tail; the resolution fixed
the skip, not the delay. Fix: `motors.emergencyStop()` as the first line of the except branch —
atomic, lock-free, exists for this purpose, and makes the crash-log delay harmless. (`stop()` in
`finally` remains the full teardown — the resolutions note about not chaining redundant calls
applied to `emergencyStop` *immediately before* `stop()`, not to an early kill seconds earlier.)

### G6. Staleness fuse covers the rate loop's sensor but not the angle loop's

**Severity: MEDIUM (fuse asymmetry) | Location: `flight.py:226-246` | Effort: small**

`FuseImuStaleness` is fed exclusively from gyro packets. If the GRV report stream dies while gyro
continues (single-feature dropout — distinct from the SensorResetError full-reset case, which is
handled), the outer loop keeps computing from a frozen quaternion with live rate damping under it:
the lever holds whatever angle the last GRV showed, indefinitely, with no error raised and nothing
in telemetry except a constant IMU quaternion. Cheap fix in the same pattern: on outer ticks,
check `utime.ticks_diff(now_ms, grv.host_ts_ms) > GRV_STALE_MS` (e.g. 100 ms = 10 missed GRV
periods) and raise. This also incidentally delivers the freshness half of F11's outer-loop
concern.

### G7. Coherence fuse accumulates unbounded healthy credit — detection latency grows with runtime

**Severity: MEDIUM (fuse design) | Location: `flight.py:184-206` | Effort: 1 line**

Validated on 06-30: the accumulator ends at −1593 after 120 s (healthy, margin comfortable). But
that healthy credit is a liability: a *mid-run* sign fault (connector glitch, driver remap after a
sensor hiccup) must first climb the accumulator from −1593 back to +300. At the measured healthy
drift (−11.8/s in hold, sign-inverted to +11.8/s after a fault), that is >2.5 minutes of fault
operation before the trip — and the credit grows linearly with run length, so a soak run
(`duration_s: null`) could bank hours of immunity. Fix: floor the accumulator at −threshold
(`self.acc_sum = max(self.acc_sum, -self.threshold)`), bounding worst-case detection at ~2x the
designed latency regardless of how long the run has been healthy.

### G8. M3/M4 are now armed and ramped on GPIO 4/5 — the F7 footgun is loaded

**Severity: MEDIUM-HIGH latent (becomes CRITICAL the day hardware is connected) | Location: `flight.py:29-32, 302-304`, `mixer.py` | Effort: small (config flag)**

The original review warned about the mixer's `(m1, m2, m1, m2)` return "the day M3/M4 are
mounted". Since then the code moved *toward* the hazard: `MotorThrottleGroup` now instantiates
four pins, `arm_motors` arms all four, `prespin_motors` ramps all four to base 600, and the
mixer's four outputs go to `setAllThrottles` every cycle. Today pins 4/5 drive nothing and this is
harmless. The day someone plugs ESCs into them — plausibly to *test* an ESC, not to fly four
motors — the bench arms at double authority under gains tuned for half, with no config change and
no warning. Fix before any such hardware day: a `vehicle.motor.pairs_enabled` (or motor count)
config key; mixer emits `throttle_min` (not base) for disabled pairs; `assert_motor_range` and the
SIL plant constant become motor-count-aware. Also update the CLAUDE.md pin table, which still
shows GPIO 4/5 as unassigned (G11).

### G9. The F2 gain translation exists only in the resolutions document

**Severity: MEDIUM (bookkeeping integrity — the project's core asset) | Location: `resolutions.md` F2 entry vs `src/config.json` history | Effort: documentation + fold into G1's re-baseline**

resolutions.md: *"Config adjusted at the same time to preserve closed-loop behavior: ki 0.10 ->
0.09, kd 0.65 -> 0.722 (review's suggested translation)."* Reality: no commit ever contained
those values (`git log -S'0.722'` on config.json is empty); the F2-fix confirmation run
(2026-06-17) and every run since flew ki=0.10, kd=0.65. So the F2 fix *did* change closed-loop
behavior (effective kd dropped 72.2 -> 65 per-second-units, ki rose 0.09 -> 0.10) — silently, and
the record says otherwise. The pre-work note in the same file ("Same kd_effective=72.2" for the
06-23 run) repeats the error. Downstream, the 2026-05-31 kd sweep's "0.65 optimal" no longer maps
to current behavior at all — and G1 shows the *actual* effective kd is ~0.86 anyway. For a project
whose stated strongest asset is that it produces evidence, the gain books currently have three
layers of divergence between config and plant. Fix: correct resolutions.md, then do one deliberate
re-baseline under G1's measured-dt fix, recording config values that finally mean what they say.

### G10. Invariants hardcode the sign contracts that config now parameterizes

**Severity: LOW-MEDIUM (QA-C half-built) | Location: `invariants.py` thresholds vs `vehicle.signs` | Effort: small**

`vehicle.signs` in config.json is a genuine win — the four load-bearing signs are explicit,
injectable, and mutation-tested. But the QA layer that verifies them does not read them:
`gyro-rate-sign` hardcodes "< -0.4", `mixer-output-sign` hardcodes "> +0.9",
`angle-error-convention` hardcodes its direction. If F9 Option A (or any legitimate sign flip)
ever lands, every affected invariant produces a false FAIL until hand-edited — the exact
drift-out-of-sync failure QA-C (§4.6 of the original review) was designed to prevent, and the
signs block was positioned to become that single source of truth. Fix: derive each invariant's
expected sign from `cfg.signs` (e.g. expected gyro correlation sign = `-gyro_sign * ...` per the
contract algebra), so firmware and QA flip in lockstep. The `configuration_loader` already parses
the block; this is plumbing, not design. (QA-S signcheck tool remains unbuilt — unchanged status,
still the right pre-requisite for the next mechanical change.)

### G11. Documentation drift — CLAUDE.md describes a codebase two refactors ago

**Severity: LOW (but violates the project's own documentation standard) | Effort: one doc pass**

Accumulated stale statements, each capable of misdirecting a future session (or a future Claude):

- **Key Constants section**: names `AXIS_CENTER`, `INNER_INTERVAL_MS`, `OUTER_INTERVAL_TICKS`,
  `IMU_REPORT_HZ`, `GRV_REPORT_HZ`, `FEEDFORWARD_LEAD_MS` "in src/main.py" — none exist;
  main.py is 5 lines; all values live in config.json.
- **Project structure**: shows flat `src/pid.py` / `src/mixer.py` (now `src/core/` with
  `control.py`), and `dependencies/BNO085/driver/` (now `src/`); deployment list likewise
  predates the `/core/` package.
- **Telemetry format**: documents `"<I16fHHHH"` (76 B) — actual is `"<I20fHHHHHH"` (96 B) with
  accuracy and lag fields.
- **Pin table**: GPIO 4/5 not listed as M3/M4 (relevant to G8).
- **Current config line**: says `angle kd=0.5` — actual 0.65; `feedforward` block renamed.
- **ui.py**: F13's active-HIGH/LOW comment contradiction, still present; CLAUDE.md also references
  `wait_for_arm`, which no longer exists (only `wait_for_go`).
- Dead code: `hz_to_period_ms` in flight.py has no callers.

### G12. Loop is silently discarding gyro samples (note, feeds G1)

**Severity: NOTE | Location: driver contract 3 + loop cycle cost**

With mean cycle cost 4.4 ms against a 3.33 ms report period, `update_sensors()` regularly drains
packets in which "only the newest survives" per report type — i.e. the loop is not merely slower
than 300 Hz, it is *sampling* a 300 Hz stream at ~225 Hz with sample dropping. The dt-from-host
measurement handles the integration correctly (the original review noted this as a strength, still
true), but D-terms see longer intervals and the effective Nyquist of the rate loop is lower than
believed. No action beyond G1's investigation; recorded so the next "why is the rate D noisy"
session starts from the right premise.

---

## Part 3 — Standing items from 2026-06-10, re-prioritized

- **F8 (microsecond dt): promoted to do-first.** It was scheduled as Phase 2 polish; G1 makes it
  load-bearing twice over — honest outer-loop dt needs honest inner-loop dt, and the loop-timing
  invariant is blind at integer-ms resolution. Do F8 + G1 as one change.
- **F10 (D-term LPF): unchanged priority, sharper motivation.** The F1 fix removed the dominant
  chatter source; what remains (GRV quantization steps, G3 lag jitter, F8 dt noise) is exactly
  what a 10–20 Hz D LPF absorbs. Sequence after F8/G1 so the cutoff is chosen against the true
  noise floor — original sequencing advice stands.
- **F6 (anti-windup semantics + conditional integration): unchanged.** Note the 06-30 run shows
  zero windup events and near-zero saturation post-F1, so the pressure is lower than when written;
  it becomes relevant again when the +/-9 deg campaign resumes (stiffer ki needs it).
- **F9 (convention cleanup decision): still open, now cheaper.** The signs block + SIL mutation
  suite means Option A (textbook rewrite) can be executed as config values + test expectations
  with the suite proving behavioral equivalence. G10 is a prerequisite either way.
- **F11 (per-report gating):** inner half is effectively done (the `sensor_ts_ms` dedup gates the
  rate loop on fresh gyro — credit where due); outer half (GRV freshness) is covered by G6's fuse
  plus, if desired, gating the angle PID update itself. Downgrade to small.
- **F12 (full roll formula, offline experiment): unchanged, still zero-hardware, still feeds
  IDEA-003.** tare.py now uses the same 2*atan2 single-axis formula as the loop — consistent, but
  consistency with a formula that ignores qj/qk (measured up to 0.12) is not correctness.
- **F14 (50 ms wait note):** the BNO085 submodule has been substantially reworked since
  (timestamping, Q-points, driver API). The note likely still applies but was not re-verified;
  re-check against the current driver whenever a MAX_DT_MS forensics session happens.
- **QA-S (signcheck tool), QA-C (single contract source):** QA-C is half-done via `vehicle.signs`
  (G10 finishes it); QA-S remains the missing layer for the next mechanical reassembly.

---

## Suggested backlog ordering

**Phase A — honest time and honest books (one session, before any further tuning):**
- [ ] G1 + F8: `ticks_us` dt in the loop; outer PID receives accumulated measured dt; investigate
      where the 4.4 ms cycle goes (sample_every toggle test); re-declare rate config honestly.
- [ ] G9: correct resolutions.md F2 entry; re-baseline gains consciously; verify the config diff
      ships.
- [ ] G3: EMA-smooth `grv_lag_ms` + clamp `lead_s`.

**Phase B — safety patches (small, independent, do in one sitting):**
- [ ] G4: red LED survives crash path.
- [ ] G5: `emergencyStop()` first line of except.
- [ ] G6: GRV staleness check on outer ticks.
- [ ] G7: floor-clamp coherence accumulator.
- [ ] G8: motor pairs_enabled config flag before any ESC touches GPIO 4/5.

**Phase C — the feedforward decision (one flight session):**
- [ ] G2: fix the invariant (grv-lag-only + deadband), then the A/B/C(/D) session: current
      formula vs grv-lag-only vs no-FF vs smoothed, >= 3 runs/arm, closed-loop KPIs decide.
      Only then sweep `actuator_lag_ms` if the actuator term earns its keep.

**Phase D — QA completion:**
- [ ] G10: invariants read expected signs from `vehicle.signs`.
- [ ] Windowed/rate-aware `gyro-rate-sign` (standing item from resolutions.md).
- [ ] G11: CLAUDE.md + F13 doc sweep.
- [ ] QA-S signcheck tool before the next mechanical change.

**Phase E — as previously scheduled:** F6, F10 (after Phase A), F9 decision, F12 offline
experiment, F7-full desaturation.

---

## Closing assessment

The 2026-06-10 review closed with: *"its real weakness was that until now it could only find out
it was wrong after being wrong on hardware. The backlog above closes exactly that gap."* Three
weeks later, the gap is demonstrably narrower: the F1 fix was verified by a unit test before it
flew, the fuses were validated against telemetry without a single failure flight, and 25 tests now
stand between a sign error and the bench. The safety debt of Part 1 is substantially paid, and
paid with the project's characteristic honesty (F4/F5b were *decided*, not ignored — a documented
"no" is a resolution).

The residual pattern this follow-up exposes is different and worth naming: **the project fixes
what it measures, and its measurements keep being one abstraction level shallower than the thing
that matters.** F2 fixed the dt *arithmetic* while the dt *assumption* (nominal = actual) stayed
wrong (G1). F1's sign fix was verified by an *estimate-RMS* instrument that turns out to have no
resolution at the relevant scale (G2), while the *closed-loop* evidence that actually proves the
fix (the chatter collapse) was sitting unexamined in the same CSVs. The resolutions file recorded
a config change that *should* have happened as if it *had* (G9). In each case the fix was real but
the verification instrument was trusted one step past its validity. The next maturity step is not
more checks — it is calibrating the checks: every instrument in the pipeline should have a known
resolution, and claims below that resolution (0.0001 deg RMS deltas, integer-ms medians at a 4.4 ms
mean) should be treated as noise by the tooling itself, not just by a careful reader.

That said — settling time went from 17–26 s to 10.2 s, approach chatter dropped an order of
magnitude, and the control path is now testable at a desk. The trajectory is right. Fix the
books, then go earn the +/-9 deg band.

---

## Appendix — Verification data

All numbers reproducible via `python tmp/check_followup_2026-07-02.py` from the project root.

```
primary run 2026-06-30_21-46-00: n=1350, duration=119.9s

FuseSensorCoherence (approx from CSV, warmup 2s):
  final=-1592.9  max=-4.6  min=-1593.5  margin to +300 trip = 304.6

FuseControlDirection: saturated rows 1/1350 (0.1%)

Feedforward RMS vs encoder (deg):
  variant         whole-run   fast(|gyro|>10, n=91)
  no-FF              0.7094           1.0980
  code(-)            0.7093           1.1454
  flip(+)            0.7165           1.0818
  grv-only(-)        0.7091           1.1227
  extra-lead sweep (whole-run): 0ms->0.7091  2ms->0.7090  4ms->0.7090
                                6.3ms->0.7093  10ms->0.7103  20ms->0.7162
  GRV_LAG_MS:  mean=5.70 median=5.60 p90=7.40 max=32.90
  GYRO_LAG_MS: mean=4.83 median=4.70 p90=6.20 max=31.60

D-term chatter, approach (t<=15s):
  2026-06-23 (ff_sign=+1, lead 12): |ANG_D| mean=38.41 p95=102.37  RATE_SP flips=40.68%
  2026-06-28 (ff_sign=-1, lead 12): |ANG_D| mean= 5.00 p95= 14.90  RATE_SP flips= 5.33%
  2026-06-30 (measured lag + 6.3):  |ANG_D| mean= 5.33 p95= 17.74  RATE_SP flips= 1.78%

Actual inner-cycle delivery vs nominal 300 Hz:
  2026-06-07: 3.88ms (258Hz) -> true outer 11.6ms  (kd x1.16, ki x0.86)
  2026-06-17: 3.89ms (257Hz) -> true outer 11.7ms  (kd x1.17, ki x0.86)
  2026-06-23: 4.26ms (235Hz) -> true outer 12.8ms  (kd x1.28, ki x0.78)
  2026-06-28: 4.43ms (225Hz) -> true outer 13.3ms  (kd x1.33, ki x0.75)
  2026-06-30: 4.44ms (225Hz) -> true outer 13.3ms  (kd x1.33, ki x0.75)

Config-history check (G9): git log -S'0.722' -- src/config.json  -> empty;
run snapshots 06-17 through 06-30 all show angle ki=0.10, kd=0.65.

Test suite: 25/25 pass (pytest tests/ -q, 0.08s).
```

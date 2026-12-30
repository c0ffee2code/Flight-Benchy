---
title: Resolutions — REVIEW-2026-07-02
updated: 2026-07-02
---

# Resolutions — REVIEW-2026-07-02

Companion to `review.md`. Records what has been implemented, with commit references and
notes on any deviation from the review's recommendation.

Findings G1–G12; suggested phases A–E in `review.md` "Suggested backlog ordering".

---

## Addressed 2026-12-20 (branch feature/flight-software-hardening, not yet flown)

- **G1 + F8:** the angle PID's dt is the sum of the measured cycle times since its previous run; the cycle time is
  measured with `ticks_us`. Telemetry `DT_MS` stays whole ms. Gains are not translated: the retune for the new power
  train starts from config values that now mean what they say.
- **G5:** after an abort, the traceback print and `crash.log` write run after the motors are stopped.
- **G6:** a game rotation vector staleness fuse (`vehicle.fuses.grv_stale_ms`), checked on outer ticks.

## Not yet addressed

Of the list below, G1, F8, G5 and G6 are addressed above. G4 and G7 refer to code since removed (LED, coherence fuse).

**Phase A — honest time and honest books:** G1 (+F8) measured outer dt, G9 record correction +
re-baseline, G3 grv_lag smoothing.

**Phase B — safety patches:** G4 (crash LED), G5 (emergencyStop in except), G6 (GRV staleness),
G7 (coherence floor clamp), G8 (motor pairs_enabled).

**Phase C — feedforward decision:** G2 (invariant fix + A/B/C flight session).

**Phase D — QA completion:** G10 (signs-driven invariants), windowed gyro-rate-sign, G11 (doc
sweep incl. F13), QA-S signcheck tool.

**Phase E — carried over from 2026-06-10:** F6, F10, F9, F12, F7-full.

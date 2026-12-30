# DR-008: Cascaded PID: an angle loop over a rate loop

**Status:** Active, on three axes since 2026-12-20
**Date:** 2026-02-17

## Context

A single PID on the fused attitude is limited by that attitude's delay: more gain turns into oscillation. Flight controllers
such as Betaflight and ArduPilot use two loops instead, one inside the other.

## Decision

```
 angle setpoint -> (+) -> ANGLE PID -> wanted rate -> (+) -> RATE PID -> mixer -> motors
                   (-)    outer, slow                 (-)    inner, fast
                    ^                                  ^
          angle, with feedforward                 gyroscope rate
```

- **The outer loop** turns an angle error into a wanted rotation rate. **The inner loop** turns the rate error into a change
  of throttle, on fresh gyroscope data.
- **Roll and pitch have both loops, yaw only the rate loop:** its angle drifts (DR-005).
- **Both run in one loop on one core.** The angle loop runs every Nth cycle of the rate loop, so the configured rates must be
  whole multiples. Which reports feed them is in DR-010.
- **Every PID gets the measured time since it last ran**, not the nominal period.
- **The rate loop's D term is taken from the measurement**, not from the error, so a step of the wanted rate causes no kick.

## What the gains mean

- Angle `kp`: degrees of error to deg/s of wanted rate. Rate `kp`: deg/s of rate error to throttle units. Their product is
  the throttle change per degree, which is the number to compare between two sets of gains.
- An integral adds up on every cycle of its loop, weighted by the time step. `iterm_limit` bounds the accumulated error, not
  the I term: the term's largest value is `ki` times the limit.
- The rate loop's D term amplifies gyroscope noise strongly, because its time step is short. It starts at zero or very small.

## Consequences

- The rate loop reacts to a disturbance before it becomes an angle error.
- There are more gains to set, and the rate loop has to be right before the angle loop means anything.
- **No gain is validated on the drone.** Gains found on the lever do not carry over: the drone has other inertia, four motors
  pushing up, no pivot and no friction to damp it. They are chosen again from recorded flights (IDEA-012).

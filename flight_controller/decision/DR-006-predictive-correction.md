# DR-006: Feedforward for the lag of the attitude

**Status:** Active. The size of the lead is not settled on the drone.
**Date:** 2026-02-15, lead split into two parts 2026-06-30

## Context

The attitude the controller gets is late: the sensor fuses and delivers it with a delay, and the ESC and motor take more time
to act on the answer. A controller that corrects where the body was, not where it is, tends to oscillate.

## Decision

Each angle is extrapolated before the angle loop sees it: the angle plus its rate times a lead time.

- **The rate is the calibrated gyroscope's**, which is much fresher than the attitude. A difference of two attitudes would
  carry the attitude's own delay.
- **The lead is the sum of a measured and a fixed part.**
  - Measured: the report lag the sensor gives with every rotation vector. The BNO08x datasheet (v1.17, section 1.3.5.3)
    defines this delay field so that the host can work out when the sample was taken.
  - Fixed: the actuator's lag, `feedforward.actuator_lag_ms`. The IMU cannot see it, and it has not been measured.

## Relationship to the other terms

The lead moves the operating point forward in time. The D term damps motion around that point. The rate loop (DR-008)
reduces the effect of the lag but does not remove it from the angle loop's input.

## Consequences

- The controller works against a smaller phase lag, at the cost of passing gyroscope noise into the angle error.
- The fixed part, 6.3 ms, is a starting value that came from the lever. It has to be chosen on the drone, from recorded
  flights, by how the closed loop behaves. Motor response times from DR-007 would give it a measured basis.
- The measured lag varies from cycle to cycle, and the angle loop's D term sees that variation
  ([IDEA-013](../ideas/IDEA-013-control-loop-open-points.md)).

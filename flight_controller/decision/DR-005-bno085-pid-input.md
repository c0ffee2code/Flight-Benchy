# DR-005: The IMU's game rotation vector is the attitude the controller works on

**Status:** Accepted
**Date:** 2026-02-15

## Context

The first controller read its angle from an encoder at the bench's pivot. A drone has no such reference: its only attitude
source is the IMU on board.

## Decision

- **The controller's attitude is the BNO085's game rotation vector** (report 0x08): gyroscope and accelerometer, fused on
  the chip. The encoder is never an input to the control loop, only a reference for the bench.
- **No magnetometer.** Motors and power wiring disturb it, and a disturbed magnetometer makes the attitude jump. The price is
  a yaw angle that drifts, so yaw is held by rate and not by angle.
- **The tare uses the game rotation vector as its basis** for the same reason. A tare on the magnetometer-based vector next
  to motors and metal stores an arbitrary heading of about 45 degrees.
- **The flight log keeps the raw quaternion.** Any angle can be computed from it later, and nothing is lost.

## Consequences

- Roll and pitch have gravity as their reference and do not drift.
- The fused attitude is late. Feedforward (DR-006) and a rate loop on the gyroscope (DR-008) deal with that.
- The sensors have to be calibrated and the calibration saved to the chip's flash
  (`dependencies/BNO085/decision/004-sensor-calibration.md`).

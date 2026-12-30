# IDEA-013: Open points in the control loop

## Problem

These are known weaknesses of the control code. They come from reading the code, not from measurements on the lever, so they
hold for the drone too. None has been judged on the drone yet.

## What is known

- **No filter on any D term or on the gyroscope.** D amplifies noise, and propellers add vibration. The usual answer is a
  low-pass filter on D and on the rate, at the price of extra delay. The cutoff has to come from a recorded spectrum.
- **The feedforward's measured lag is used raw.** It varies by several milliseconds from cycle to cycle and has rare long
  peaks. The angle loop's D term turns each change into a jump. Smoothing the lag, and an upper limit on the lead, would keep
  the slow part only.
- **The age of the rotation vector is not in the lead.** The lag the sensor reports ends when the report arrives. The time
  from then until the angle loop runs is known, and not added.
- **The integral does not know about saturation.** It is bounded by `iterm_limit`, but it keeps growing while the output or a
  motor is at its limit. The limit is also easy to misread: it bounds the accumulated error, not the I term (DR-008).
- **The mixer clips each motor on its own.** The configuration check keeps the sum of the three rate loops' limits inside the
  throttle range, so no motor clips today. That costs authority: with a base throttle near either end of the range, little is
  left for the loops. The usual answer is to shift all four motors together and give up yaw first.

## What a solution has to settle

- Which of these matter on the drone. That needs a recorded flight: the noise on D, and how often a limit is reached.
- The order: filters before raising any D gain, saturation handling before raising the limits.

## Depends on

A flight log from the drone (`telemetry.sink` is `none` today), and IDEA-012.

# IDEA-014: Commands from a source, and a mixer that keeps control at its limits

**Status:** specified, not built. Everything here is built and tested on the PC, without motors.

## Problem

Throttle and wanted attitude are built into the controller when it is created: `motor.base_throttle` from `vehicle.json`, the
angles from `flight_plan.json`, a yaw rate of zero in the code. The controller should not know where its commands come from. A
flight plan and a remote control are two senders of the same thing, and all four values have to be able to change in flight.

The mixer cannot take a moving throttle yet. It adds the control loops' corrections to the throttle and then clips each motor
on its own. Today the configuration check makes clipping impossible, by allowing only a base throttle with room on both sides.
A throttle stick covers the whole range, and a clipped motor loses part of the correction or turns it around. With corrections
of roll 80, pitch 40, yaw 20 and motors allowed 65 to 600:

| Throttle | Motors today | Correction delivered (roll / pitch / yaw) | Motors as specified here |
|---|---|---|---|
| 400 | 460, 500, 260, 380 | 80 / 40 / 20 | the same |
| 580 | 600, 600, 440, 560 | 50 / 30 / 30 | 560, 600, 360, 480: 80 / 40 / 20 |
| 80  | 140, 180, 65, 65   | 47 / 10 / -10 | 265, 305, 65, 185: 80 / 40 / 20 |

The two changes belong together: a live throttle on today's mixer is worse than what there is now.

## Scope

In: the command and its sources, the flight plan as the first source, the mixer, the integral at a limit, the configuration
check, the flight log's fields, tests.

Out, each a later step: the receiver as the second source (protocol, stick scaling, arming switch: IDEA-011), filters
(IDEA-013), a change of gains.

## 1. Commands and their sources

```
flight plan (steps over time) --+
                                +--> source --> command --> control core --> mixer --> M1..M4
receiver (sticks, switch) ------+               throttle, roll, pitch, yaw rate
```

**The command** is the only thing the control core knows about its input: throttle, roll angle, pitch angle (degrees), yaw
rate (deg/s).

- Signs are the body's: roll positive right side down, pitch positive nose up, yaw rate positive nose right.
- Values are physical, not stick positions. Turning a stick into degrees belongs to the receiver's source.
- Throttle is in the driver's units. The core limits it to `throttle_min` to `throttle_max` and makes it an integer.
- The core has one method to set the command; `step()` keeps its arguments and uses the latest one. **The core has no default
  command and never reads the flight plan:** it is built from `vehicle.json` alone, and `step()` before the first command is an
  error.

**The source is the receiver's interface, and it is injected.** The flight loop is handed one object and never asks which kind
it is. Two classes offer that interface:

- `FlightPlanReceiver`, built now: a stub that stands in for the radio and takes its commands from the flight plan.
- The real receiver, later: the radio's driver, plus the scaling of sticks to degrees.

`flight.run()` is the one place that picks and builds the object. The tests inject their own.

The interface has four parts:

| | `FlightPlanReceiver` | Real receiver (later) |
|---|---|---|
| `start(now)`: the motors are armed and idle | the plan's clock starts here | nothing |
| `poll(now)`: bring the command up to date | works out the values for this moment | reads new messages |
| wants the motors: yes or no | yes until the plan has ended | the arming switch |
| time of the newest command | always now | when the last good message came |

The flight loop does the same for every source:

1. Wait until the source wants the motors and commands minimum throttle; then arm. A plan wants them at once.
2. Call `start`, then run the control loop. Poll once per angle-loop cycle and pass the command to the core.
3. When the source no longer wants the motors, leave the loop and stop them: a normal end.
4. When the newest command is older than `fuses.command_stale_ms`, trip a fuse, as for a silent IMU: an aborted run. This is
   the loss of the radio link, and it is tested now with a source that falls silent. What to do other than stopping is
   IDEA-011's question.

The source is chosen in `vehicle.json`, `command.source`. The only accepted value now is `flight_plan`; the receiver adds
one. There is no fallback from one source to the other. A plan could also be flown through the radio, by whatever sends to the
receiver; nothing on the drone would change for that.

**The flight plan becomes a list of steps.** Each step gives the four values, the time to get there from the step before
(`ramp_s`, a straight line) and the time to stay (`hold_s`). Today's run, written that way:

```json
{ "steps": [
  { "throttle": 65,  "roll_deg": 0, "pitch_deg": 0, "yaw_rate_dps": 0, "ramp_s": 0,   "hold_s": 5 },
  { "throttle": 400, "roll_deg": 0, "pitch_deg": 0, "yaw_rate_dps": 0, "ramp_s": 3.5, "hold_s": 121 }
] }
```

- Every key is required. The first step starts at `throttle_min` with `ramp_s` 0. `hold_s` of the last step may be null: no end.
- **What this replaces:** `duration_s`, `setpoint`, `motor.base_throttle`, the whole `startup` section and `core/startup.py`.
  Idling and ramping up are the first steps of a plan. With a receiver the motors idle after arming until the stick is raised.
- **One consequence:** the ramp now runs inside the control loop, as in the hand-held climb from 270 to 600. No code is needed
  for it, because a ramp is only a moving throttle.

## 2. Mixer

The mixer takes the throttle with every call, next to the three corrections. For each motor the correction is the sum of its
mix factors times the three outputs, as now. Let `highest` and `lowest` be the largest and smallest of the four corrections.

**In the air:**

1. If `throttle + highest` is above `throttle_max`, lower the throttle to `throttle_max - highest`.
2. Otherwise, if `throttle + lowest` is below `throttle_min`, raise the throttle to `throttle_min - lowest`.
3. Each motor gets that throttle plus its correction.

The differences between the motors, and so the corrections, stay whole. What gives way is the average thrust.

**On the ground** step 2 is replaced: the throttle is not raised. All four corrections are scaled by
`(throttle - throttle_min) / -lowest`, so the lowest motor sits exactly at `throttle_min`. At minimum throttle all four motors
idle evenly. Without this rule a drone standing on a slope would speed its motors up with the stick at zero and tip over.
With the example above at throttle 80 it gives 86, 90, 65, 77.

**Details that matter:**

- One shift always suffices. The check in section 4 guarantees that `highest - lowest` fits into the throttle range, so after
  one shift the other end is inside it too. Yaw never has to be given up, and there is no scaling in the air.
- Keep today's rounding: each correction is truncated towards zero, then added to an integer throttle. Work out the shift
  from the truncated corrections.
- Keep the final clamp of each motor as a guard. It must never act; the tests say so.
- The mixer runs in the control loop: no lists, no printing, one returned tuple as today.

**Air and ground.** The core starts on the ground. It switches to air when the commanded throttle first reaches a new setting,
`motor.airborne_throttle`, and stays there until the run ends. It does not switch back when the throttle is lowered: cutting
the throttle in the air must not cost control. After landing, the pilot disarms.

## 3. Integrals

- **On the ground all integrals are held at zero.** A drone that stands still cannot correct its angle, and the integral would
  only build up a kick for lift-off.
- **A PID whose output is at its `output_limit` does not integrate further in that direction.** It does integrate back. This
  is a change in `pid.py`, for every loop.
- `iterm_limit` stays as it is. The mixer gives no feedback to the loops: in the air it always delivers the full correction.

## 4. Configuration

- **New key** `motor.airborne_throttle`: an integer above `throttle_min` and not above `throttle_max`. It has to lie clearly
  below the hover throttle, which is not measured (IDEA-012). Placeholder until it is: 200.
- **The motor range check changes.** Its present form, base throttle plus and minus the sum of the three rate limits, goes.
  With R, P and Y the `output_limit` of the roll, pitch and yaw rate loops, the largest possible spread between two motors is
  the larger of `2 * (R + P)` and `2 * max(R, P) + 2 * Y`. It must not exceed `throttle_max - throttle_min`. Today: 320 of 535.
- **New keys** `command.source` and `fuses.command_stale_ms` (section 1).
- **The flight plan is checked:** the rules in section 1, every throttle an integer inside the range, times not negative, angles
  within 45 degrees either way.
- **The mix table check gains one rule:** the products of any two columns, summed over the four motors, are zero. The formula
  above relies on it, and so does a correction about one axis that leaves the others alone. The present table passes.
- The checks run on the PC and before arming, as now, through `check_configuration`.

## 5. Flight log

The commands have to be in the record: without them a flown flight cannot be judged. New fields: the commanded roll and pitch
angle, the commanded yaw rate, and the commanded throttle, before the mixer shifts it. The average of M1 to M4 shows the shift.
The record grows from 168 to 182 bytes. `record_format.py`, the recorder's packing call and the round-trip tests change in the
same commit. The sentence there that yaw's setpoint is zero goes.

## 6. Files

| File | Change |
|---|---|
| `src/core/commands.py` (new) | `FlightPlanReceiver`: reading and checking the plan, the values at a given moment. Hardware-free |
| `src/core/control.py` | the command and its method, no flight plan any more, air or ground, the new range check |
| `src/core/mixer.py` | throttle as an argument, the shift, the ground rule, the mix table's new check |
| `src/core/pid.py` | no integration beyond the output limit, a way to hold the integral at zero |
| `src/core/fuses.py` | the limit for an old command; the existing staleness fuse does the work |
| `src/core/startup.py` | deleted, with its tests |
| `src/flight.py` | the loop's four rules from section 1; the ramp and the duration go |
| `src/core/record_format.py`, `src/telemetry/recorder.py` | the four new fields |
| `config/`, `tests/fixtures/` | both files in the new form |
| `pc/`, `tools/deploy.py` | exports, among them the length of a plan in seconds; `commands.py` on the upload list, `startup.py` off it |
| `SPEC.md` (sections 1, 3, 5, 6, 10), `README.md` | the behaviour above, see section 8 |

**The bench uses what goes away**, and follows in the same change:

- `run.py` and `check_config.py` use `duration_s` and the start-up's length: both become the plan's length.
- The analyser's `configuration_loader.py` reads `setpoint.roll_deg` and `base_throttle`: both become the last step's values.
- `preflight_check.py` builds a `ControlCore`: only from `vehicle.json` now.

23 bench tests fail already, because the bench still expects the lever. No others may start to.

A decision record for command sources, the mixer rule and the air and ground states is written when this is built (next free
number: DR-020). It replaces DR-014's place for the setpoint; degrees stay.

## 7. Tests

Mixer:

- The three rows of the table above, and the ground example.
- Random throttles over the whole range and corrections up to the limits, in the air: every motor inside its range, the final
  clamp never acts, and the delivered roll, pitch and yaw equal the asked ones to within 1 throttle unit.
- The same on the ground: every motor inside its range, and the average never above the commanded throttle (1 unit allowed for
  rounding). At `throttle_min` all four motors are at `throttle_min`.
- At throttle 400 the result equals today's mixer.

Sources:

- The plan's values at the start, in the middle of a ramp, in a hold, at the exact change of step, and after the end.
- Bad plans are refused on the PC and before arming.
- The flight program with stub hardware (`tests/test_flight_run.py`) and a source written for the test: it does not arm while
  the throttle is up or the motors are not wanted, ends normally when they are no longer wanted, and aborts when the source falls
  silent. This is what shows that the loop does not care who sends.

Core:

- `step()` without a command is an error. A new command acts on the next `step()`; the yaw rate command turns the right pair of motors up.
- A throttle outside the range is limited.
- Air and ground: starts on the ground, switches at the setting, stays in the air when the throttle drops.
- Integrals stay zero on the ground, stop at the output limit and come back from it.
- Configurations refused: a spread that does not fit, `airborne_throttle` missing or out of range, a mix table with two equal
  columns.

Simulation (`tests/test_sil.py`): the present cases, now with a command; a whole plan from idle to the end; an angle command
is followed; a disturbance is corrected at throttle just above the minimum and at the maximum.

## 8. Done when

- All vehicle tests pass, also with the folder alone, and the bench has no new failures.
- The loop's timing is measured on the Pico without motors, before and after: `step()` costs at most 10 % more.
- **`SPEC.md` is updated to what was built**, in the same change as the code. Until then it describes the code without any of
  this. Section by section:
  - 1, purpose: the control input and the ramp inside the control loop are no longer "not built";
  - 3, architecture: the injected receiver, the command into the control core, the mixer, air and ground, the flight loop's steps;
  - 5, configuration: the flight plan as steps, the keys that go and the new ones, the checks;
  - 6, public surface: the record of 182 bytes, the validators, the length of a plan in place of the start-up's;
  - 10, open questions: the base throttle, the closed-loop start-up and the allocations in the loop.
- `README.md` is updated in the same change.

Then, with the owner's go: the motor check, and a hand-held run with the plan of section 1, which should feel as before once
the ramp is over.

## 9. For the owner to decide

- **`airborne_throttle`:** 200 is a guess. It has to be below the throttle at which the drone lifts off, and above what one uses
  on the ground.
- **Largest angle and yaw rate for the sticks.** Not needed here. Suggested for the receiver step: 30 degrees and 90 deg/s.

## Depends on

Nothing. The receiver (IDEA-011) is a second source and changes neither the control core nor the flight loop's rules.

This settles the last two points of [IDEA-013](IDEA-013-control-loop-open-points.md): saturation in the integral and in
the mixer.

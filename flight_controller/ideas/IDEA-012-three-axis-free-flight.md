# IDEA-012: Three-axis free flight -- control, mixer, signs and thrust for a quad X frame

## Background

The drone flies on three axes with upward thrust: four 1104 motors on an OpenESC-20x20 (README). So far it has only been held
by hand.

## What is known

**IMU mounting on the frame.** The nose is the end where the USB cable plugs into the Pico. The IMU's x axis points
right, y points forward and z points up. With roll positive for the right side down, pitch positive for the nose up and
yaw positive clockwise seen from above:

- roll is the IMU's rotation about y, same sign;
- pitch is the IMU's rotation about x, same sign;
- yaw is the IMU's rotation about z, inverted.

This was found by tilting the frame by hand (`flight_controller/src/imu_axes_check.py`), which settles axes and signs,
not angles. The gyro axes follow the same mapping by construction and have not been checked separately.

## Built so far

The vehicle is the X-quad only (`flight_controller/src/core/control.py`, `SPEC.md`): attitude from the full quaternion
through a configured mounting (`sensor_orientation.body_from_imu`), roll and pitch angle loops over three rate loops,
yaw by rate only, an X-quad mix table in `vehicle.json`, three gyroscope axes in the flight loop, and per-axis
telemetry. On 2026-12-30 it ran with props on, held by hand, up to throttle 600, which is above liftoff; every axis pushed
back against disturbances. Nothing was recorded.

## What a solution has to settle

- **Gains for the drone.** None of the present ones is validated on it (DR-008). They are chosen from recorded flights.
- **Hover throttle.** It is below 600, and otherwise unknown. The thrust curve per motor and prop (DR-007) was never measured.
- **A closed-loop start-up.** The motors ramp to the base throttle with the control loop off, which a drone that is not held
  does not survive.
- **The loop's budget** with three rate loops at 300 Hz, measured on the Pico 2 in flight.
- **Known weaknesses of the loop** ([IDEA-013](IDEA-013-control-loop-open-points.md)).
- **The steps to free flight:** in a harness that limits how far the drone can go, then free.

## Depends on

IDEA-011 (independent of the PC).

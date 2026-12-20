# IDEA-012: Three-axis free flight -- control, mixer, signs and thrust for a quad X frame

## Background

The controller stabilises one axis of a lever whose motors push down (README, "Sign convention"). Free flight needs
three axes and upward thrust from the same frame and power train: four 1104 motors on a KM55A2 4-in-1 ESC (DR-017).

## What is known

**IMU mounting on the frame.** The nose is the end where the USB cable plugs into the Pico. The IMU's x axis points
right, y points forward and z points up. With roll positive for the right side down, pitch positive for the nose up and
yaw positive clockwise seen from above:

- roll is the IMU's rotation about y, same sign;
- pitch is the IMU's rotation about x, same sign;
- yaw is the IMU's rotation about z, inverted.

This was found by tilting the frame by hand (`flight_controller/src/imu_axes_check.py`), which settles axes and signs,
not angles. The gyro axes follow the same mapping by construction and have not been checked separately.

The lever configuration takes its roll from the IMU's x axis with one inversion flag, which on this frame is pitch. A
quad needs a per-axis mapping.

## Built so far

The vehicle is the X-quad only (`flight_controller/src/core/control.py`, `SPEC.md`): attitude from the full quaternion
through a configured mounting (`sensor_orientation.body_from_imu`), roll and pitch angle loops over three rate loops,
yaw by rate only, an X-quad mix table in `vehicle.json`, three gyroscope axes in the flight loop, per-axis telemetry,
and a control-direction fuse per angle axis. Tested on the PC only. Still open below: the signs and spin directions on
hardware, the throttle range and hover, the closed-loop start-up, and the bench's mounts and pipelines.

## What a solution has to settle

- **Attitude from the full quaternion.**
  - The angle loop reads roll from one `atan2` of two quaternion components, which holds only for rotation about a
    single axis.
  - Three axes need roll, pitch and yaw (or an attitude error taken directly in quaternions), and the gyro's three
    axes for the rate loops.
- **Cascaded loops per axis.**
  - Roll and pitch angle loops over rate loops, and a yaw rate loop (DR-008 structure, three times).
  - The loop budget at 300 Hz with three rate loops has to be measured on the Pico 2, not assumed.
- **Mixer.**
  - An X-quad mix replaces `LeverMixer` (M3's milestone made the mixer swappable for exactly this).
  - Motor positions and spin directions are fixed by the frame. Yaw comes from the props' torque, so the spin
    directions have to be checked (bidirectional DShot eRPM gives magnitude only, so direction is checked another way).
- **Signs for upward thrust.**
  - Every sign in `vehicle.signs` was derived for motors pushing down, and has to be derived again.
  - The preflight sweep (DR-018) is the bench's tool for checking signs, but it needs a mount that frees one axis at a
    time.
- **Throttle range and hover.**
  - The DShot driver accepts throttle 48-500. 500 is a bench ceiling for what has been tested, not an ESC limit.
  - Hover throttle for the vehicle's mass is unknown: the thrust curve per motor and prop (DR-007) was never measured.
  - Both have to be settled before the first hover. Throttles above 500 are tested on the DShot bench first, then the
    thrust curve is measured.
- **Bench steps before free flight.**
  - The three-axis code runs on the lever with only the roll axis free.
  - Then on a mount that frees pitch or yaw, before it leaves the bench.

## Depends on

IDEA-011 (independent of the PC), DR-007 (thrust characterisation), throttle ceiling tested above 500 on the DShot bench.

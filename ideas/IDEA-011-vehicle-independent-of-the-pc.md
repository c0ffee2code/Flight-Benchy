# IDEA-011: Vehicle independent of the PC -- arming, failsafe, flight log and control input on board

## Background

After DR-018 the flight controller (`flight_controller/`) no longer needs the bench's encoder. It still needs the PC
for everything around a flight:

- `mpremote` starts it;
- `session_name.txt` names its log;
- a PC watchdog kills it;
- Ctrl-C is the operator's stop.

A free-flying vehicle has no USB cable, so all of that has to live on the vehicle or come over a radio link.

## What a solution has to settle

- **Arming and disarming on board.**
  - What starts a flight: a switch on the RC link, or a scripted start after a delay.
  - What arming requires, a preflight on the vehicle itself: IMU healthy and converged, every ESC replying, level
    within limits.
  - Disarming goes through `motors.stop_motors()`, as every exit does today.
- **Failsafe.**
  - Loss of the control link: hold, then disarm after a timeout.
  - A tilt limit.
  - The spin fuse (IDEA-010).
  - IMU staleness (exists).
  - A Core 1 loop failure (exists).
  - Each one has to end in the same stop path, and has to be testable on the bench first.
- **Flight log location.**
  - SD on the flight Pico, as now (DR-016): it works, but it keeps SD writes on Core 0, which DR-017 notes spread the
    DShot frame spacing.
  - Streamed to a small board that flies with the vehicle.
  - Session naming without the PC: an RTC is on the I2C bus but unused since DR-017, or a counter.
- **Control input.**
  - An RC receiver (protocol, a driver, a core to run it on).
  - Scripted setpoints.
  - The setpoint representation (DR-014) has to grow from roll only to roll, pitch, yaw and throttle.
- **How the bench keeps testing it.** The wingman's encoder recording and the PC analysis stay as the bench's view of a
  vehicle that runs on its own.

## Depends on

DR-018 (vehicle and bench separated). IDEA-010 (spin fuse) for one failsafe.

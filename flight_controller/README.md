# Flight controller

The drone: a three-axis X-quad flown from a Raspberry Pi Pico 2, in MicroPython. This folder holds everything that flies,
its configuration, its tests, and the tools that load and start it. It needs nothing from the test bench. It is to become
its own repository.

How the code works and what others may rely on is in [SPEC.md](SPEC.md). This file is the hardware, how to use it, and
what comes next.

## Hardware

- **Raspberry Pi Pico 2** — Main microcontroller (RP2350, dual-core)
- **BNO085 IMU** — 9-axis IMU with onboard sensor fusion; game rotation vector (GRV, 0x08) for outer angle loop, calibrated gyroscope (0x02) for inner rate loop
- **OpenESC-20x20 rev3.1 4-in-1 ESC (AM32 2.22)** — the ESC the drone flies with; bidirectional DShot600 via PIO on GPIO 6-9, with per-motor eRPM replies (see [DR-017](decision/DR-017-bidirectional-dshot-four-motors.md)). Hardware facts and limits: [OPENESC_20X20.md](../dependencies/DShot/specification/OPENESC_20X20.md)
- **4x BETAFPV LAVA 1104 7200KV motors** with Gemfan 2218 three-blade props
- **Adafruit Micro SD SPI Breakout** ([#4682](https://www.adafruit.com/product/4682)) — MicroSD for black box telemetry logging
- **Adafruit PCF8523 RTC Breakout** ([#5189](https://www.adafruit.com/product/5189)) — on the I2C bus, no longer used by a flight (the PC names each session)

## Motor positions on the drone

Seen from above, with the Pico's USB end as the nose:

| Motor | GPIO | Position | Turns | ESC setting "direction reversed" |
|-------|------|-------------|-------------------|-----|
| M1    | 6    | rear left   | counter-clockwise | on  |
| M2    | 7    | front left  | clockwise         | off |
| M3    | 8    | rear right  | clockwise         | off |
| M4    | 9    | front right | counter-clockwise | on  |

The mix table (`vehicle.mixer.motors` in `vehicle.json`) follows from this. All four motors are wired to the ESC in the
same order, so the directions depend on the ESC setting: an ESC with default settings turns its motor clockwise.

## Pin assignments

Flight Pico:

| GPIO | Function |
|------|----------|
| 2, 3 | BNO085 reset, interrupt |
| 4, 5 | I2C bus 0 SDA, SCL: BNO085 (`0x4A`), on the PiCowbell Stemma QT pins |
| 6-9 | Motors 1-4 DShot (ESC channels 1-4) |
| 15 | Start line: high from just before arming until the motors are stopped |
| 16-19 | SD card on SPI0: MISO, CS, SCK, MOSI |

The flight Pico from above, USB at the top. The numbers inside the board are physical pins; `GPn` is GPIO n, and a pin
with no function next to it is not assigned.

```text
                              ┌─────┐
                      ┌───────┤ USB ├───────┐
                 GP0  │  1    └─────┘   40  │ VBUS
                 GP1  │  2              39  │ VSYS  Buck converter +
                 GND  │  3              38  │ GND   Buck converter -
   BNO085 reset  GP2  │  4              37  │ 3V3_EN
BNO085 interrupt GP3  │  5              36  │ 3V3 OUT  BNO085 VIN, SD 3V
     BNO085 SDA  GP4  │  6              35  │ ADC_VREF
     BNO085 SCL  GP5  │  7              34  │ GP28
     BNO085 GND  GND  │  8              33  │ AGND
  Motor 1 DShot  GP6  │  9              32  │ GP27
  Motor 2 DShot  GP7  │ 10    Pico 2    31  │ GP26
  Motor 3 DShot  GP8  │ 11              30  │ RUN
  Motor 4 DShot  GP9  │ 12   (RP2350)   29  │ GP22
                 GND  │ 13              28  │ GND
                 GP10 │ 14              27  │ GP21
                 GP11 │ 15              26  │ GP20
                 GP12 │ 16              25  │ GP19  SD MOSI
                 GP13 │ 17              24  │ GP18  SD SCK
                 GND  │ 18              23  │ GND   SD GND
                 GP14 │ 19              22  │ GP17  SD CS
     Start line  GP15 │ 20    DEBUG     21  │ GP16  SD MISO
                      └─────────────────────┘
```

Power for the flight Pico comes from the battery through the ESC and a buck converter, into VSYS (pin 39, 1.8-5.5 V)
and GND (pin 38):

```text
┌─────────┐      ┌────────────────┐      ┌────────────────┐      ┌─────────────┐
│ Battery ├──────┤ OpenESC 4-in-1 ├──────┤ Buck converter ├──────┤ Flight Pico │
└─────────┘      │ ESC            │      └────────────────┘      └─────────────┘
                 └───────┬────────┘
                         │
                 ┌───────┴────────┐
                 │ Motors 1-4     │
                 └────────────────┘
```

The constants are in `src/board.py` (I2C, IMU, SD), `src/motors.py` (motors) and `src/start_line.py`
(GPIO 15).

## How it works, in short

- **Control (`src/core/`, hardware-free, unit-tested on the PC).** The vehicle is the X-quad, as if it flew free; the bench is a rig that holds some of its axes still. `ControlCore` runs a cascaded PID in the body's axes:
  - The IMU's mounting (`vehicle.sensor_orientation.body_from_imu`) remaps the BNO085's rotation vector and gyroscope into the body's axes.
  - Roll and pitch angle loops run on the game rotation vector. A feedforward term predicts the current angle from the measured report lag plus a fixed actuator lag (DR-006).
  - Roll, pitch and yaw rate loops run on the calibrated gyroscope; yaw has no angle loop. Loop rates come from `vehicle.loops.{angle|rate}.frequency_hz` (DR-008, DR-010).
  - The X-quad mix table (`vehicle.mixer.motors`) turns the three outputs into four throttles.
- **Flight (`src/flight.py`).** The inner loop runs on IMU data delivery: no new gyro sample, no cycle. Fuses abort a run on IMU staleness and on a stale game rotation vector; their limits, and the motor start-up before the loop opens, are in `vehicle.json`. The flight controller has no encoder: it reads only `vehicle.json` and `flight_plan.json` (DR-018).
- **Motors (`src/motors.py`, DShot driver in `dependencies/DShot`).**
  - Four bidirectional DShot600 motors use PIO state-machine pairs (0,1), (2,3) in PIO0 and (4,5), (6,7) in PIO1.
  - The driver's `update()` runs on Core 1 every 1045 µs.
  - Arming takes at least 2 s and completes only when every ESC replies.
  - Throttle is 0 or 48-1000.
  - Every exit sends throttle 0 through the live loop before the signal ends (DR-017).
- **Telemetry (`src/telemetry/`, DR-002, DR-016).** Binary records (`core/record_format.py`, 168 bytes) go to a pre-allocated file on the SD card; time-gated GC keeps the loop's timing even. Each record ends with every motor's latest raw DShot reply, decoded to eRPM on the PC.

## Configuration

Two files in `config/`, each the source of truth for its own keys and copied raw, never re-serialised. The keys are
described in `SPEC.md`, section 5.

- `vehicle.json`: `loops` (per axis), `motor`, `startup`, `fuses`, `feedforward`, `sensor_orientation.body_from_imu`, `mixer`, `telemetry` (the flight log). Uploaded to the Pico and copied into the SD run folder; read by the flight controller. `telemetry.sink` is `sd` or `none` (no card wired: the flight program records nothing, and a bench run is refused);
- `flight_plan.json`: `duration_s`, `setpoint`. Uploaded and copied the same way; read by the flight controller.

## Loading and flying it

Commands are run from the folder that holds this one, which provides the drivers in `dependencies/`. The flight Pico is
on COM7.

- **Deploy:** `python flight_controller/tools/deploy.py --full` checks the configuration, uploads the source, the drivers
  and the two configuration files, then hard-resets the Pico. Without `--full` it uploads the configuration only.
- **Fly:** `python flight_controller/tools/pico_run.py flight_controller/src/flight.py`, after a deploy. Ctrl-C on the PC
  is not a reliable stop: cut the ESC's power.
- **Check the motors:** `python flight_controller/tools/pico_run.py flight_controller/tools/motor_check.py`. It spins each
  motor alone and reports its eRPM.
- **Check the IMU axes** (after mounting on a frame): `python flight_controller/tools/pico_run.py flight_controller/src/imu_axes_check.py`.
  It calls out moves and names the angle each one changed; no motors.
- **Tare the IMU:** `python -m mpremote connect COM7 run flight_controller/tools/tare.py`.
- **Empty the SD card:** `python -m mpremote connect COM7 run flight_controller/tools/clear_sd.py`. It deletes every flight
  on the card.
- **Tests:** `python -m pytest` in this folder. They need no hardware and nothing outside it.

A recorded flight (`telemetry.sink` `sd`) leaves a folder `/sd/flights/<session>/` on the card:
- raw copies of the vehicle's own configuration files, `vehicle.json` and `flight_plan.json`;
- the telemetry log: `log.tmp` while the run is recording, `log.bin` after a clean close;
- `meta.txt` (outcome and device facts);
- `crash.log`, written only after a failure.

## Status and next steps

### Three-axis control: FLIES IN THE HAND (2026-12-30)

The vehicle is the X-quad only (`src/core/control.py`), with roll and pitch angle loops over roll, pitch and yaw rate loops, the
IMU's mounting and the mix table from `vehicle.json`, and per-axis telemetry. It is tested against a three-axis
simulation. On 2026-12-30 it ran with props on, held by hand: 120 s at base throttle 250, then a climb from 270 to 600
inside the running control loop and 30 s at 600. Every axis pushed back against disturbances, and 600 is above liftoff.
This is a judgement by feel: nothing was recorded, and the gains and the hover throttle are not settled. The bench pipelines (preflight sweep, pull, analysis, config check) still expect the lever and have not
followed (DR-019, amendment of 2026-12-20).

### Towards free flight

- A start-up that stabilises from the first moment: today the motors ramp to the base throttle with the control loop off.
- Arming, a stop that needs no cable, failsafes and control input on board
  ([IDEA-011](ideas/IDEA-011-vehicle-independent-of-the-pc.md)).
- Commands from an exchangeable source (flight plan now, receiver later), and a mixer that keeps control at its limits: specified, next to be built
  ([IDEA-014](ideas/IDEA-014-live-commands-and-mixer-limits.md)).
- The hover throttle, and gains tuned from recorded flights
  ([IDEA-012](ideas/IDEA-012-three-axis-free-flight.md)).
- The known weaknesses of the control loop ([IDEA-013](ideas/IDEA-013-control-loop-open-points.md)).
- A spin fuse ([IDEA-010](ideas/IDEA-010-motor-spin-fuse.md)).

## Known issues

### BNO085 intermittent I2C EIO crash

Rare `OSError: [Errno 5] EIO` on `imu.update_sensors()` during a run. First captured 2026-02-23 (`ticks_ms=163752`, ~2 min 44 s into run). Likely cause: BNO085 internal firmware assert or watchdog reset leaving the I2C bus in an inconsistent state. The traceback is written to `crash.log` in the run's SD session folder, and the run's outcome line names the error. Needs dedicated uptime / stability test runs to reproduce reliably before a fix is designed.

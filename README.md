# Flight Benchy

A drone's flight controller on a Raspberry Pi Pico 2, and the test bench it was developed on. The project is for learning
flight control: sensor fusion, control loops and motor control, first on a single-axis lever, now on a real X-quad.

The repository has two parts:

- **[flight_controller/](flight_controller/README.md)**: the drone. Everything that flies, its hardware and pins, its
  configuration, and the tools that load and start it. It needs nothing from the bench and is to become its own repository.
- **[bench/](bench/README.md)**: the test bench. The lever, the encoder and its recorder, the programs that run and judge a
  flight from the PC, and the flight data.

The bench uses the flight controller, never the other way round. Both use the drivers in `dependencies/`.

## Project structure

```
├── flight_controller/       # The drone (future own repository)
│   ├── README.md, SPEC.md   # Hardware and use; how the code works and its public surface
│   ├── config/              # vehicle.json (loops, motors, IMU mounting, mixer, telemetry), flight_plan.json (duration, setpoint)
│   ├── src/                 # Everything that flies on the drone, deployed to the flight Pico
│   │   ├── flight.py        # Entry point, run from the PC: control loop, fuses, outcome report
│   │   ├── motors.py        # Four bidirectional DShot motors: build, arm, stop
│   │   ├── core1_runner.py  # The DShot command loop on Core 1
│   │   ├── start_line.py    # The start line output
│   │   ├── board.py         # IMU wiring: I2C bus, pins, address
│   │   ├── imu.py           # IMU bring-up (GRV + calibrated gyro)
│   │   ├── imu_axes_check.py # Raw three-axis IMU readout for checking the mounting (/imu-axes)
│   │   ├── core/            # Hardware-free control logic (unit-tested on the PC)
│   │   │   ├── control.py   # ControlCore: three-axis cascaded PID, feedforward, config checks
│   │   │   ├── attitude.py  # Quaternion to roll, pitch, yaw; the IMU's mounting
│   │   │   ├── fuses.py     # Staleness fuses
│   │   │   ├── startup.py   # Motor start-up between arming and the control loop
│   │   │   ├── pid.py       # PID controller with anti-windup and term introspection
│   │   │   ├── mixer.py     # X-quad mixer and its mix table
│   │   │   └── record_format.py # The telemetry record, shared with the PC decoder
│   │   └── telemetry/
│   │       ├── recorder.py  # TelemetryRecorder, SdSink, BlackholeSink (telemetry.sink "none")
│   │       └── sdcard.py    # SD card SPI driver (micropython-lib, with stop bit fix)
│   ├── pc/                  # What the PC imports: log.bin decoder, ControlCore, config checks (never deployed)
│   ├── tools/               # deploy, pico_run, motor_check, tare (IMU), clear_sd
│   ├── tests/               # Every test of the vehicle: control, PID, mixer, closed-loop simulation, deploy
│   ├── decision/, ideas/    # Decision records and backlog about the drone
│   ├── reviews/             # Reviews of the control loop
│   └── specification/       # Reference material: the motors, a Betaflight configuration of a similar drone
├── bench/                   # The test bench
│   ├── README.md, SPEC.md   # Hardware, how a run works, history; what the bench expects from the drone
│   ├── bench.json           # Start angle, encoder
│   ├── specification.json   # KPI acceptance thresholds
│   ├── recorder/            # encoder_recorder.py: runs on the wingman, records the AS5600
│   ├── flight-runner/       # run.py: one flight end to end; preflight.py: the sweep on its own;
│   │                        #   scripts/: check_config, preflight_sweep/_check, record_encoder,
│   │                        #   encoder_stream, pull_flights, vehicle_path
│   ├── flight-analyser/     # run.py: gate -> plots -> verdict -> diagnose -> report
│   ├── tests/               # PC tests of the two pipelines and their contract with the flight controller
│   ├── test_runs/flights/   # One folder per run, created by the first one
│   ├── decision/, ideas/    # Decision records and backlog about the bench
│   └── specification/       # Datasheets of bench parts
└── dependencies/            # Git submodules, shared: AS5600, BNO085, DShot (driver + DShot test bench), PCF8523
```

Decision records (DR-NNN) and ideas (IDEA-NNN) share one numbering across the two parts.

## Getting started

Clone with submodules:
```bash
git clone --recurse-submodules <repo-url>
```

Run every test, on the PC: `python -m pytest`. Loading and flying the drone: [flight_controller/README.md](flight_controller/README.md).
Running a bench flight: [bench/README.md](bench/README.md).

## License

See individual submodule repositories for their licenses.
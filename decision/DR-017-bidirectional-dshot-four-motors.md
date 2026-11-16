# DR-017: Bidirectional DShot, Four Motors, PC-Orchestrated Runs

**Status:** Implemented in code — 2026-11-15; bench verification pending. Gains and throttle settings not yet retuned.
**Relates to:** DR-002 (telemetry logging), DR-004 (operator interface), DR-007 (thrust characterization), DR-016 (deterministic telemetry I/O)

## Problem

The lever bench moves to the power train of the DShot test bench: a Skystar KM55A2 4-in-1 ESC on AM32 2.22, four BETAFPV
LAVA 1104 7200KV motors, Gemfan 2218 three-blade props. Everything the control loop knew about its actuators is for the
previous two motors and ESCs.

At the same time, the DShot driver was rewritten. The old facade ran its own command loop on Core 1, armed with a fixed
500 ms window, clamped throttles, and offered a single stop call. The new driver deliberately does none of that:

- The application owns the command loop and must call it at a steady period (1045 µs on AM32).
- Arming is non-blocking. It lasts at least 2 s and, with bidirectional DShot, ends only once every ESC has replied steadily.
  An ESC that never replies keeps the group arming forever, so the timeout belongs to the application.
- Throttle is 0 or 48–500. Anything else raises, never clamps. 1–47 are DShot commands; the 500 ceiling is a temporary
  limit that holds until higher throttles are tested on the DShot bench.
- Stopping is the application's job: throttle 0 has to go out through the still-running loop before the signal ends.
  Ending the signal alone leaves an ESC holding its last throttle until AM32's signal-loss timeout.
- A reply capture is not proof that the ESC replied. A silent ESC lets the receiver capture the driver's own frame,
  which can pass the CRC.

The Pimoroni Display Pack is removed from the bench. Its LED occupied GPIO 6–8, which is where the DShot bench wires
the ESC. Its buttons were the only way to start a run from main.py, a path the PC pipeline never used.

## Decision

### 1. Four bidirectional motors on GPIO 6–9

The ESC channels 1–4 sit on GPIO 6–9, the same wiring the DShot bench runs its four-motor scenarios on. All four motors
are bidirectional at DSHOT600. A bidirectional motor uses its transmit state machine and the one above it for the reply
receiver, and the pair fills most of a PIO block's instruction memory. The layout is therefore the bench's own: two pairs in
PIO0 (state machines 0–3), two in PIO1 (4–7). Nothing else on the Pico uses PIO.

Bidirectional from the start rather than a unidirectional port first. With a new ESC, motors and props, a
unidirectional flight has no baseline to be compared against. The reply-gated arming then gives a liveness check of
every ESC for free.

The mixer is unchanged: M3 shares M1's lever end and gets M1's command, M4 shares M2's. A motor check spins each motor
alone so the operator can confirm that wiring matches that assumption.

### 2. The command loop on Core 1, the stop through the loop

The DShot bench's paced runner (deadline-anchored, skips whole periods when late) runs the driver's update on Core 1.
Core 0 keeps the sensor-driven control loop. The bench's runner and its stop helper are used as they are, deployed from the
submodule, so a fix there reaches the lever bench with the next submodule update.

Every exit path — clean end, fuse trip, exception, Ctrl-C from mpremote — stops the motors the same way: throttle 0 while
the loop runs, then stop the loop, then end the signal. A loop that does not stop in time turns the outcome into an abort,
because ending the signal then races the loop.

### 3. Throttle range is checked before anything is armed

A config whose throttle range lies outside 48–500 is refused on the PC, before anything is loaded into the Pico: no
deploy, no position reset, no motor turns. The PC reads the limits from the driver's source, so they are never copied.
The Pico repeats the check before the SD session and before arming. A throttle outside the range would otherwise
raise in the middle of a flight. The current gains and throttle settings belong
to the old power train and exceed the ceiling, so flights are refused until they are retuned for the new motors. That is
intended: retuning is a separate step that follows this migration.

### 4. eRPM: raw on the Pico, decoded on the PC

Decoding a reply is too slow to do for four motors every control cycle. The Pico therefore logs each motor's latest raw
capture with every telemetry record. The PC decodes it with the driver's own decoder into one eRPM column per motor:
empty for no valid reply, 0 for AM32's "not running". The analysis draws eRPM against commanded throttle per lever end.

### 5. No spin fuse yet

The DShot bench aborts when a motor commanded to spin reports no real eRPM for 2 s. A first port decoded one capture on
every outer tick of the control loop. That puts a decode in the control cycle at 100 Hz, which is too much, and it was
removed before any flight. What counts as a real eRPM stays in one place for the motor check and a future fuse. The fuse
returns once the decode cost is measured and the first flights' eRPM columns show how often a healthy motor goes
without a real reply (IDEA-010).

### 6. Runs orchestrated from the PC, as on the DShot bench

The PC names each session (YYYY-MM-DD_hh-mm-ss). Its first step is to create the session folder and session.json, with
command, git commit, dirty flag and config hash, so that every later failure is kept with its session. Then it runs the
tests and validates the config. It deploys the config and the session name, hard-resets the Pico (bidirectional captures read zero
in a reused interpreter), resets the lever position, resets again, then starts the flight and waits for it to exit under
a watchdog. The console is kept as run.log. Then it pulls that session by name and analyses it. A failure before the
flight is recorded as start_failure, a failed pull as pull_failure.

The Pico reports facts and decides nothing beyond whether the flight ran to its end: a console summary with one Outcome
line, and meta.txt in the SD session (folded into session.json on the PC). The PC records the facts and judges. The RTC is
no longer needed for a run, since the folder name comes from the PC.

GPIO 15 is the wingman's start line. It is high from just before arming until the motors are stopped. With no wingman
attached, it drives an unconnected pin.

## Alternatives Considered

- **Raise the driver's throttle ceiling to fit the old config.** Rejected. The ceiling is the driver's statement of what has
  been tested, and the old throttle values describe motors that are no longer on the bench.
- **Decode eRPM on the Pico for every motor every cycle.** Rejected: it costs decode time in every control cycle for data
  the PC can derive afterwards from the raw captures.
- **Copy the bench's runner into this repository.** Rejected for now. Deploying it from the submodule keeps one copy; if
  the bench's helper ever changes in a way the lever bench should not follow, copy it then.

## Consequences

### Positive

- One power train and one way of running across both benches: the DShot bench's arming, stop and liveness evidence applies here.
- Every run leaves session.json and run.log on the PC, including runs that never started or were refused.
- Per-motor eRPM makes actuator behaviour visible for the first time, and gives DR-007 a source of RPM data.

### Negative / Trade-offs

- No closed-loop flight is possible until the throttle and gain settings are retuned for the new motors.
- Arming takes at least 2 s plus the reply gate, and an ESC reboot while arming adds several seconds.
- Until the spin fuse returns, a motor that stops replying mid-flight is not caught on the Pico; only the eRPM columns
  show it afterwards.
- SD writes on Core 0 are known, from the DShot bench, to spread the frame spacing of Core 1's loop. The lever bench writes
  telemetry throughout a flight. Whether that affects the ESC is not known; the wingman can measure it.

## Verification

- PC tests: the throttle-range check and the PC-side config validation; the PC record format matching the Pico's; eRPM decoding of not-running, running
  and corrupt replies; a decoded CSV row carrying the eRPM columns.
- Bench, in order: full deploy; motor check (all four arm and report real eRPM; the operator confirms which end each
  motor pushes down); position reset; one run.py with the current config, which must be refused at check_config, before any
  deploy, and still leave session.json with the start_failure.
- Closed-loop flights follow the retuning.

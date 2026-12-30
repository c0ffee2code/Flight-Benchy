"""Runs an update function on Core 1 at a fixed period: the DShot command loop (motors.py)."""
import _thread
import utime


class Core1Runner:
    """
    Calls update() every interval_us on Core 1, from start() until stop().

    An exception on Core 1 never reaches the console: it ends the loop and is kept in `error`, which the caller
    checks (motors.check_runner).
    """

    # How often stop() re-checks whether the loop has exited
    POLL_US = 200

    # How long stop() waits for the loop to exit: well above the longest garbage collection pause of Core 1 (14 ms)
    STOP_TIMEOUT_MS = 200

    def __init__(self, update, interval_us):
        if interval_us <= 0:
            raise ValueError("interval_us must be positive: an unpaced loop is not supported")
        self.update = update
        self.interval_us = interval_us
        self.running = False
        self.stopped = True              # set by the loop as it exits
        self.schedule_behind_count = 0   # how often a call ran past the next deadline; reset by start()
        self.error = None

    def start(self):
        """Start the loop on Core 1. Does nothing when it is already running."""
        if self.running:
            return
        self.error = None
        self.schedule_behind_count = 0
        self.stopped = False
        self.running = True  # before the thread exists: loop() tests it immediately
        try:
            _thread.start_new_thread(self.loop, ())
        except Exception as e:
            # Core 1 may still be busy with an earlier thread. Left set, `running` would make every later start()
            # return without starting anything.
            self.running = False
            self.stopped = True
            self.error = e
            raise

    def stop(self, timeout_ms=STOP_TIMEOUT_MS):
        """
        Stop the loop and wait until it has exited. Returns whether it did.

        False means Core 1 may still be inside update(); `error` then says so.
        """
        self.running = False
        for _ in range(timeout_ms * 1000 // self.POLL_US):
            if self.stopped:
                return True
            utime.sleep_us(self.POLL_US)
        if self.stopped:
            return True
        self.error = RuntimeError("Core 1 loop did not exit within " + str(timeout_ms) + "ms")
        return False

    def loop(self):
        """
        The loop itself; start() runs it on Core 1.

        Each deadline is counted from the previous one, so the period does not depend on what update() costs. A call
        that overruns is not made up for by a burst: the schedule skips forward by whole periods.
        """
        update = self.update
        interval_us = self.interval_us
        try:
            ticks_us = utime.ticks_us
            ticks_add = utime.ticks_add
            ticks_diff = utime.ticks_diff
            sleep_us = utime.sleep_us
            next_due = ticks_us()
            while self.running:
                update()
                next_due = ticks_add(next_due, interval_us)
                remaining = ticks_diff(next_due, ticks_us())
                if remaining <= 0:
                    self.schedule_behind_count += 1
                    while remaining <= 0:
                        next_due = ticks_add(next_due, interval_us)
                        remaining = ticks_diff(next_due, ticks_us())
                sleep_us(remaining)
        except Exception as e:
            self.error = e
            self.running = False
        finally:
            self.stopped = True

"""Public-state monotonicity monitor. Shadow operation has no execution feedback."""

from .contracts import CLOCK_TOLERANCE_S, hash_public_state, number, require, stamp


class FeedbackMonitor:
    def __init__(self, timeout_s=.25):
        require(number(timeout_s) and timeout_s > 0, "invalid_watchdog_timeout")
        self.timeout_s = timeout_s
        self.reset()

    def reset(self):
        self.feedback_timestamp = None
        self.feedback_hash = None
        self.last_check = None
        self.watch_started = None
        self.fault_state = None

    def latch(self, reason):
        if self.fault_state is None:
            self.fault_state = reason

    def status(self):
        if self.fault_state is not None:
            state = "FAULT_LATCHED"
        elif self.feedback_timestamp is None:
            state = "WAITING_FOR_FIRST_FEEDBACK"
        else:
            state = "FEEDBACK_CURRENT"
        return {
            "watchdog_state": state,
            "fault_state": self.fault_state,
            "public_state_feedback_time": self.feedback_timestamp,
            "public_state_hash": self.feedback_hash,
            "execution_feedback_time": None,
        }

    def observe_state(self, state):
        time = state["state_timestamp"]
        require(stamp(time), "invalid_feedback_timestamp")
        guard_hash = hash_public_state(state)
        last = self.feedback_timestamp
        if last is not None and time < last - CLOCK_TOLERANCE_S:
            self.latch("feedback_time_reversed")
        elif last is not None and abs(time - last) <= CLOCK_TOLERANCE_S:
            if guard_hash != self.feedback_hash:
                self.latch("feedback_mutated_at_same_time")
        else:
            self.feedback_timestamp = time
            self.feedback_hash = guard_hash
        return self.status()

    def poll(self, now):
        require(stamp(now), "invalid_watchdog_clock")
        if self.last_check is not None and now < self.last_check - CLOCK_TOLERANCE_S:
            self.latch("watchdog_clock_reversed")
        else:
            self.last_check = now
            if self.watch_started is None:
                self.watch_started = now
            anchor = self.feedback_timestamp if self.feedback_timestamp is not None else self.watch_started
            if now - anchor > self.timeout_s + CLOCK_TOLERANCE_S:
                self.latch("watchdog_feedback_timeout")
        return self.status()

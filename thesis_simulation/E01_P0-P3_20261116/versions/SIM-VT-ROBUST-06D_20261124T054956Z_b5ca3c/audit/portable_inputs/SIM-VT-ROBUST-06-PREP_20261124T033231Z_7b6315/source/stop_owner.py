"""Single-process, software-only arbiter for eight simulated reference channels.

No transport, callbacks, actuator writer, hardware or physics module is imported.
Production writers cannot be composed into the public API. All public updates lock.
"""
from dataclasses import dataclass
from copy import deepcopy
import math
import threading
import time

AXES = tuple("Joint%d" % i for i in range(1, 7)) + ("left_finger", "right_finger")
IDENTITY = ("model_hash", "scene_hash", "path_hash", "source_state_hash", "trial_id")


@dataclass(frozen=True)
class Clock:
    step: int
    sim_ns: int
    wall_ns: int


@dataclass(frozen=True)
class Policy:
    arm_speed: float           # rad/s, per axis absolute maximum
    finger_speed: float        # m/s, per slider
    gap_speed: float           # m/s, relative slider speed
    dwell_ns: int
    ack_timeout_ns: int        # monotonic wall clock
    feedback_timeout_ns: int   # monotonic wall clock
    hold_drift_arm: float      # rad, relative to ALL_SETTLED sample
    hold_drift_finger: float   # m
    provenance: str

    def __post_init__(self):
        numeric = (self.arm_speed, self.finger_speed, self.gap_speed,
                   self.dwell_ns, self.ack_timeout_ns, self.feedback_timeout_ns,
                   self.hold_drift_arm, self.hold_drift_finger)
        if not self.provenance or not all(math.isfinite(x) and x > 0 for x in numeric):
            raise ValueError("policy must provide all positive finite criteria and provenance")


def vec8(seq):
    if len(seq) != 8 or not all(math.isfinite(float(x)) for x in seq):
        raise ValueError("eight finite values required")
    return tuple(float(x) for x in seq)


class EightAxisOwner:
    """At most one owner per trial ID and process. A closed epoch cannot be reopened.

    Only software proposals can be advanced. The adapter is an immutable reference
    schedule, never an execution graph. A new authorized trial requires a new ID.
    """
    _claimed = set()
    _claim_lock = threading.Lock()

    def __init__(self, identity, adapter, clock, *, policy, authorization, period_ns=2000000):
        from stop_owner_adapter import ReferenceSchedule
        if type(adapter) is not ReferenceSchedule:
            raise ValueError("only the inert immutable reference schedule is supported")
        if set(identity) != set(IDENTITY) or not all(isinstance(v, str) and v for v in identity.values()):
            raise ValueError("source identities and new trial are required")
        for k in IDENTITY[:-1]:
            if len(identity[k]) != 64 or any(c not in "0123456789abcdef" for c in identity[k]):
                raise ValueError("invalid SHA-256: " + k)
        if adapter.path_hash != identity["path_hash"]:
            raise ValueError("schedule identity mismatch")
        if authorization != {"scope":"software_dry_run", "trial_id":identity["trial_id"],
                             "path_hash":identity["path_hash"]}:
            raise ValueError("explicit trial-bound software authorization missing")
        if policy is not None and not isinstance(policy, Policy):
            raise ValueError("invalid policy")
        if not isinstance(clock,Clock) or not all(type(v) is int and v >= 0 for v in vars(clock).values()):
            raise ValueError("invalid initial clock")
        if period_ns <= 0 or type(period_ns) != int:
            raise ValueError("invalid observation period")
        with self._claim_lock:
            if identity["trial_id"] in self._claimed:
                raise ValueError("duplicate or closed trial ID")
            self._claimed.add(identity["trial_id"])
        self._lock = threading.RLock()
        self._identity = dict(identity)
        self._schedule = adapter
        self._origin = self._clock = clock
        self._period = period_ns
        self._policy = policy
        self._ref = vec8(adapter.at(0))
        self._dqref = (0.,)*8
        self._index = 0
        self._token = object()
        self._state = "RUNNING"
        self._latched = False
        self._stop_id = None
        self._request = self._freeze = self._last_fb = None
        self._last_q = self._hold_q = None
        self._quiet = [None, None]
        self._group_ok = [False, False]
        self._events = []
        self._event("initialized")

    def lease(self):
        with self._lock:
            return self._token if self._state == "RUNNING" else None

    @property
    def events(self):
        with self._lock:
            return deepcopy(self._events)

    def _event(self, name, **detail):
        row = dict(self._identity, event=name, event_index=len(self._events),
                   source_step=self._clock.step, sim_time_ns=self._clock.sim_ns,
                   wall_time_ns=self._clock.wall_ns, reference_index=self._index,
                   arm_index=self._index, finger_index=self._index, q_reference8=self._ref,
                   dq_reference8=self._dqref, state=self._state, stop_latched=self._latched, stop_id=self._stop_id,
                   reference_owner="eight_axis_software_owner",
                   action={"RUNNING":"SOFTWARE_ONLY","FAULT":"BLOCKED","HOLDING":"HOLD"}.get(self._state,"STOP"))
        row.update(detail)
        self._events.append(row)
        return deepcopy(row)

    def _fault(self, reason, **detail):
        self._state, self._latched, self._token = "FAULT", True, None
        self._dqref = (0.,)*8
        return self._event("fault", reason=reason, **detail)

    def _check(self, clock, identity):
        if self._state == "FAULT":
            return self._event("blocked", reason="latched_fault")
        if not isinstance(clock,Clock) or not all(type(v) is int and v >= 0 for v in vars(clock).values()):
            return self._fault("invalid_clock")
        dt = clock.step - self._clock.step
        if dt < 0 or clock.wall_ns < self._clock.wall_ns or clock.sim_ns-self._clock.sim_ns != dt*self._period:
            return self._fault("clock_discontinuity", rejected_clock=vars(clock))
        self._clock = clock
        if identity != self._identity:
            return self._fault("identity_changed", attempted_identity=identity if isinstance(identity,dict) else None, mismatched_fields=[k for k in IDENTITY if not isinstance(identity,dict) or identity.get(k)!=self._identity[k]])
        if self._policy:
            if self._state == "STOP_REQUESTED" and clock.wall_ns-self._request.wall_ns > self._policy.ack_timeout_ns:
                return self._fault("stop_ack_timeout")
            base = self._last_fb or self._freeze or self._origin
            if clock.wall_ns-base.wall_ns > self._policy.feedback_timeout_ns:
                return self._fault("feedback_watchdog")
        return None

    def advance(self, lease, clock, identity, *, producer="paired"):
        with self._lock:
            err = self._check(clock, identity)
            if err: return err
            if self._latched:
                return self._event("stale_reference", reason="writer_fenced", attempted_producer=producer)
            if lease is not self._token or producer != "paired":
                return self._fault("unauthorized_reference_writer", attempted_producer=producer)
            if clock.step != self._origin.step+self._index+1:
                return self._fault("skipped_or_duplicate_reference_tick")
            try:
                new = vec8(self._schedule.at(self._index+1))
            except (ValueError, IndexError):
                return self._fault("invalid_or_exhausted_schedule")
            self._index += 1
            self._dqref = tuple((a-b)*1e9/self._period for a,b in zip(new,self._ref))
            self._ref = new
            return self._event("advance")

    def request_stop(self, stop_id, scope, clock, identity):
        with self._lock:
            err = self._check(clock, identity)
            if err: return err
            if not isinstance(stop_id,str) or not stop_id or scope not in ("all","arm","fingers"):
                return self._fault("unknown_stop_request")
            if self._latched:
                return self._event("duplicate_stop", requested_id=stop_id, requested_scope=scope)
            self._stop_id, self._request = stop_id, clock
            self._latched, self._token, self._state = True, None, "STOP_REQUESTED"
            self._dqref = (0.,)*8
            return self._event("stop_request", requested_scope=scope, fenced_scope="all_eight", freeze_snapshot_pending=True)

    def accept_stop(self, stop_id, clock, identity, *, wall_reader=time.monotonic_ns):
        with self._lock:
            err = self._check(clock, identity)
            if err: return err
            if self._state != "STOP_REQUESTED" or stop_id != self._stop_id:
                return self._fault("unexpected_ack")
            try:
                received = wall_reader()
            except Exception:
                return self._fault("accept_clock_unavailable")
            err = self._check(Clock(clock.step,clock.sim_ns,received), identity)
            if err: return err
            self._state = "STOP_LATCHED"
            timing = "process_monotonic_ns" if wall_reader is time.monotonic_ns else "injected_test_clock"
            self._event("stop_accept", wall_provenance=timing)
            # Fence closed at request. Seal the eight references and both cursors atomically.
            self._frozen_at = (self._index,self._index,tuple(float(x) for x in self._ref))
            self._state = "REFERENCE_FROZEN"
            try:
                finished = wall_reader()
            except Exception:
                return self._fault("freeze_clock_unavailable")
            err = self._check(Clock(clock.step,clock.sim_ns,finished),identity)
            if err: return err
            self._freeze = self._clock
            return self._event("reference_freeze", wall_provenance=timing)

    def poll(self, clock, identity):
        with self._lock:
            err = self._check(clock, identity)
            return err or self._event("watchdog_tick")

    def observe(self, clock, identity, *, q, dq, reference_echo, axes=AXES, valid=True):
        with self._lock:
            err = self._check(clock, identity)
            if err: return err
            if valid is not True or not isinstance(axes,(tuple,list)) or tuple(axes) != AXES:
                return self._fault("feedback_invalid_or_axis_mismatch", input_valid=valid, input_axis_order=axes)
            try:
                q, dq, echo = vec8(q), vec8(dq), vec8(reference_echo)
            except (TypeError, ValueError, OverflowError):
                return self._fault("invalid_feedback_vector")
            if not (-.05 <= q[6] <= 0 and 0 <= q[7] <= .05):
                return self._fault("actual_finger_coordinate_out_of_range", observed_finger_positions=q[6:])
            if echo != self._ref:
                return self._fault("reference_echo_changed", observed_reference=echo)
            if self._last_fb is None and clock.step not in (self._origin.step,self._origin.step+1):
                return self._fault("missing_first_feedback")
            if self._last_fb and clock.step != self._last_fb.step+1:
                return self._fault("missing_or_replayed_feedback", previous_step=self._last_fb.step)
            last, lastq = self._last_fb, self._last_q
            self._last_fb, self._last_q = clock, q
            detail = dict(q_actual8=q, dq_actual8=dq, reference_echo8=echo, feedback_valid=True)
            self._event("feedback", **detail)
            if not self._freeze or clock.step <= self._freeze.step:
                return self._events_copy_last()
            if not self._policy:
                return self._fault("physical_settling_criteria_unbound")
            p = self._policy
            # Both measured velocity and finite-difference position must be consistent with quiet.
            # Two consecutive real post-freeze samples establish first usable interval.
            interval_valid = last is not None and last.step >= self._freeze.step
            velocities = list(dq)
            delta = [(v-prev)*1e9/self._period for v,prev in zip(q,lastq)] if interval_valid else [math.inf]*8
            quiet = [interval_valid and max(map(abs, velocities[:6]+delta[:6])) <= p.arm_speed,
                     interval_valid and max(map(abs, velocities[6:]+delta[6:])) <= p.finger_speed
                     and max(abs(velocities[7]-velocities[6]), abs(delta[7]-delta[6])) <= p.gap_speed]
            if self._hold_q is not None:
                drift = [abs(x-y) for x,y in zip(q,self._hold_q)]
                if not all(quiet) or max(drift[:6])>p.hold_drift_arm or max(drift[6:])>p.hold_drift_finger:
                    return self._fault("post_settle_motion_or_drift")
                if self._state == "ALL_SETTLED":
                    self._state = "HOLDING"
                    return self._event("hold_start")
                return self._event("hold_feedback")
            for i, ok in enumerate(quiet):
                if not ok:
                    if self._group_ok[i]:
                        self._event("settlement_revoked", group=("arm","finger")[i])
                    self._quiet[i], self._group_ok[i] = None, False
                elif self._quiet[i] is None:
                    self._quiet[i] = last.sim_ns
            self._state = "DECELERATING"
            for i, start in enumerate(self._quiet):
                if start is not None and clock.sim_ns-start>=p.dwell_ns:
                    newly_settled = not self._group_ok[i]
                    self._group_ok[i] = True
                    self._state = ("ARM_SETTLED","FINGER_SETTLED")[i]
                    if newly_settled:
                        self._event(("arm_settled","finger_settled")[i])
            if all(self._group_ok):
                self._state = "ALL_SETTLED"
                self._hold_q = q
                return self._event("all_settled")
            return self._event("settlement_check", arm_settled=self._group_ok[0], finger_settled=self._group_ok[1])

    def _events_copy_last(self):
        return deepcopy(self._events[-1])

    def end_hold(self, clock, identity):
        with self._lock:
            err = self._check(clock, identity)
            if err: return err
            if self._state != "HOLDING" or self._last_fb.step != clock.step:
                return self._fault("hold_end_requires_current_qualified_feedback")
            if getattr(self,"_ended",False):
                return self._event("duplicate_hold_end")
            self._ended = True
            return self._event("hold_end")

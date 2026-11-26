"""Research-only interruption of the original r27 fixed-close component.

This adapter selects references and verifies receipts. Only the original
physics owner can write actuator targets and perform a simulation step.
"""
import math
from time import monotonic_ns


HOLD_PHASE = "research_gripper_hold"
MAX_OPENING_M = 0.05
REFERENCE_EPS_M = 1e-12
TIME_EPS_S = 1e-9


def _vector(value, label):
    try:
        result = tuple(float(v) for v in value)
    except (TypeError, ValueError, OverflowError) as error:
        raise ValueError(label + " requires eight finite values") from error
    if len(result) != 8 or not all(math.isfinite(v) for v in result):
        raise ValueError(label + " requires eight finite values")
    return result


def _opening(reference):
    return reference[-1] - reference[-2]


def _receipt_value(value):
    if type(value) in (str, int, bool) or value is None:
        return value
    if type(value) is float and math.isfinite(value):
        return value
    return None


def _check_fingers(reference):
    left, right = reference[-2:]
    if not (-MAX_OPENING_M / 2 <= left <= 0 <= right <= MAX_OPENING_M / 2
            and 0.0 <= _opening(reference) <= MAX_OPENING_M):
        raise ValueError("GRIP01_REFERENCE_OUTSIDE_50MM_ENVELOPE")
    if abs(left + right) > REFERENCE_EPS_M:
        raise ValueError("GRIP01_FIXED_CLOSE_REQUIRES_OPPOSED_REFERENCES")


class GripStop:
    """Hand off from the owned closing curve to the last written reference.

    Startup, every write, and every physical feedback receipt have separate
    states. For completed step n the command writes at t=n*dt, the physical
    integration is n+1, and post-forward measurements are attributed to n+1.
    An accepted STOP is terminal within this isolated component session.
    """

    def __init__(self, run_id, trial_id, curve_id, initial_reference,
                 final_reference, preparation_steps, closing_steps, dt_s=.002,
                 emit=None):
        if not all(isinstance(identity, str) and identity
                   for identity in (run_id, trial_id, curve_id)):
            raise ValueError("GRIP01_OWNED_CURVE_IDENTITY_REQUIRED")
        if (type(preparation_steps) is not int or preparation_steps < 1
                or type(closing_steps) is not int or closing_steps < 1
                or dt_s != .002):
            raise ValueError("GRIP01_FROZEN_PHASE_OR_STEP_MISMATCH")
        start = _vector(initial_reference, "initial reference")
        end = _vector(final_reference, "final reference")
        _check_fingers(start)
        _check_fingers(end)
        if end[:6] != start[:6] or _opening(end) >= _opening(start):
            raise ValueError("GRIP01_INVALID_ORIGINAL_CLOSE_SCOPE")
        self.run_id = run_id
        self.trial_id = trial_id
        self.curve_id = curve_id
        self.start = start
        self.end = end
        self.preparation_steps = preparation_steps
        self.closing_steps = closing_steps
        self.dt_s = dt_s
        self.emit = emit
        self._sequence = 0
        self._requests = {}
        self._step = 0
        self._time_s = 0.0
        self._last_written = start
        self._last_phase = None
        self._pending = None
        self._frozen = None
        self._stop_request = None
        self._reference_receipt = None
        self._write_receipt = None
        self._feedback_receipt = None
        self._holding_steps = 0
        self._original_close_steps = 0
        self._old_curve_rejected = 0

    @property
    def latched(self):
        return self._frozen is not None

    @property
    def active(self):
        return (
            self._last_phase == "finger_closing" and self._pending is None
            and not self.latched
        )

    @property
    def frozen_reference(self):
        return self._frozen

    def holding_reference(self):
        if not self.latched:
            raise RuntimeError("GRIP01_HOLD_REFERENCE_UNAVAILABLE")
        return self._frozen

    def _emit(self, event, step, time_s, **fields):
        self._sequence += 1
        row = {
            "event": event, "step": step, "time_s": time_s,
            "wall_ns": monotonic_ns(), "trial_id": self.trial_id,
            "run_id": self.run_id, "curve_id": self.curve_id,
            "receipt_seq": self._sequence, **fields,
        }
        if self.emit is not None:
            self.emit(row)
        return row

    def _check_clock(self, step, time_s, expected_step):
        if (type(step) is not int or step != expected_step
                or type(time_s) not in (int, float) or not math.isfinite(time_s)
                or abs(time_s - step * self.dt_s) > TIME_EPS_S):
            raise RuntimeError("GRIP01_STEP_TIME_ORDER_MISMATCH")

    def request(self, request_id, run_id, curve_id, completed_step, time_s, reason):
        """Accept only a current request against an already active curve."""
        fields = {name: _receipt_value(value) for name, value in {
            "request_id": request_id, "requested_run_id": run_id,
            "requested_curve_id": curve_id, "requested_step": completed_step,
            "requested_time_s": time_s, "trigger_reason": reason,
            "phase": self._last_phase,
        }.items()}
        self._emit("stop_sent", self._step, self._time_s, **fields)
        self._emit("stop_received", self._step, self._time_s, **fields)
        identity = (run_id, curve_id, completed_step, time_s, reason)
        accepted = False
        if not isinstance(request_id, str) or not request_id:
            disposition = "INVALID_REQUEST_ID"
        elif request_id in self._requests:
            disposition = ("DUPLICATE_IDEMPOTENT" if self._requests[request_id] == identity
                           else "CONFLICTING_REQUEST_ID")
        else:
            self._requests[request_id] = identity
            if run_id != self.run_id or curve_id != self.curve_id:
                disposition = "STALE_OR_WRONG_CURVE"
            elif (type(completed_step) is not int or completed_step != self._step
                    or type(time_s) not in (int, float) or not math.isfinite(time_s)
                    or abs(time_s - self._time_s) > TIME_EPS_S):
                disposition = "STALE_OR_FUTURE_REQUEST"
            elif not isinstance(reason, str) or not reason:
                disposition = "INVALID_TRIGGER_REASON"
            elif self.latched:
                disposition = "ALREADY_LATCHED"
            elif not self.active:
                disposition = "CURVE_NOT_ACTIVE"
            else:
                _check_fingers(self._last_written)
                self._frozen = self._last_written
                accepted = True
                disposition = "ACCEPTED_HOLD_LAST_WRITTEN"
        row = self._emit("stop_adjudicated", self._step, self._time_s,
                         accepted=accepted, reason=disposition, latched=self.latched, **fields)
        if accepted:
            self._stop_request = row
        return row

    def _original_reference(self, original, phase, step):
        closing_end = self.preparation_steps + self.closing_steps
        if step < self.preparation_steps:
            expected = "close_support_preparation"
        elif step < closing_end:
            expected = "finger_closing"
        else:
            expected = "contact_hold"
        if phase != expected:
            raise RuntimeError("GRIP01_ORIGINAL_PHASE_MISMATCH")
        reference = _vector(original, "original command")
        _check_fingers(reference)
        if reference[:6] != self.start[:6]:
            raise RuntimeError("GRIP01_ORIGINAL_ARM_REFERENCE_CHANGED")
        low, high = _opening(self.end), _opening(self.start)
        opening = _opening(reference)
        if (opening < low - REFERENCE_EPS_M or opening > high + REFERENCE_EPS_M
                or opening > _opening(self._last_written) + REFERENCE_EPS_M):
            raise RuntimeError("GRIP01_ORIGINAL_CLOSE_NOT_MONOTONIC")
        if ((phase == "close_support_preparation" and reference != self.start)
                or (phase == "contact_hold" and reference != self.end)):
            raise RuntimeError("GRIP01_ORIGINAL_HOLD_NOT_BOUND")
        return reference

    def command(self, original, applied, phase, completed_step, time_s):
        """Return the exact reference the original actuator writer may consume."""
        self._check_clock(completed_step, time_s, self._step)
        if self._pending is not None:
            raise RuntimeError("GRIP01_PREVIOUS_STEP_UNCONFIRMED")
        if _vector(applied, "last applied command") != self._last_written:
            raise RuntimeError("GRIP01_LAST_ACTUATOR_WRITE_MISMATCH")
        if self.latched:
            if original is not None or phase != HOLD_PHASE:
                self._old_curve_rejected += 1
                self._emit("old_curve_reference_rejected", completed_step, time_s,
                           requested_phase=phase, actuator_write_permitted=False)
                raise RuntimeError("GRIP01_OLD_CLOSING_CURVE_REUSED")
            reference = self._frozen
            if self._reference_receipt is None:
                self._reference_receipt = self._emit(
                    "hold_reference_selected", completed_step, time_s,
                    request_id=self._stop_request["request_id"],
                    reference=reference, next_integration_step=completed_step + 1,
                    reference_source="last_already_written_fixed_close_reference",
                    overrides_original_curve=True,
                    numeric_change_from_last_write=False,
                )
        else:
            reference = self._original_reference(original, phase, completed_step)
        self._pending = {"step": completed_step, "reference": reference, "phase": phase,
                         "written": False}
        return reference

    def written(self, actual, completed_step, time_s):
        """Verify the original owner's actual target readback before integration."""
        self._check_clock(completed_step, time_s, self._step)
        pending = self._pending
        if (pending is None or pending["step"] != completed_step or pending["written"]
                or _vector(actual, "actual command") != pending["reference"]):
            raise RuntimeError("GRIP01_WRITER_DID_NOT_COMMIT_SELECTED_REFERENCE")
        self._last_written = pending["reference"]
        pending["written"] = True
        if self.latched and self._write_receipt is None:
            self._write_receipt = self._emit(
                "hold_reference_written", completed_step, time_s,
                request_id=self._stop_request["request_id"], reference=self._last_written,
                next_integration_step=completed_step + 1,
            )

    def feedback(self, public_qpos, public_qvel, measured_gap_m, completed_step, time_s):
        """Confirm participation of the selected reference in an actual step."""
        self._check_clock(completed_step, time_s, self._step + 1)
        pending = self._pending
        if pending is None or not pending["written"] or pending["step"] != completed_step - 1:
            raise RuntimeError("GRIP01_PHYSICAL_FEEDBACK_WITHOUT_MATCHING_WRITE")
        position = _vector(public_qpos, "public joint positions")
        velocity = _vector(public_qvel, "public joint velocities")
        if not math.isfinite(measured_gap_m):
            raise ValueError("GRIP01_NONFINITE_GEOMETRIC_APERTURE")
        self._step = completed_step
        self._time_s = time_s
        self._last_phase = pending["phase"]
        self._pending = None
        if self.latched:
            self._holding_steps += 1
            if self._feedback_receipt is None:
                self._feedback_receipt = self._emit(
                    "hold_feedback_confirmed", completed_step, time_s,
                    request_id=self._stop_request["request_id"],
                    effective_write_step=pending["step"],
                    joint_qpos=position, joint_qvel=velocity,
                    aperture_m=measured_gap_m, signed_opening_m=_opening(position),
                    physical_stop_claimed=False,
                )
        elif self._last_phase == "finger_closing":
            self._original_close_steps += 1

    def summary(self):
        return {
            "run_id": self.run_id, "trial_id": self.trial_id, "curve_id": self.curve_id,
            "source_initial_reference": self.start, "source_final_reference": self.end,
            "opening_scope_m": [_opening(self.end), _opening(self.start)],
            "preparation_steps": self.preparation_steps, "closing_steps": self.closing_steps,
            "stop_latched": self.latched, "original_closing_steps": self._original_close_steps,
            "verified_held_steps": self._holding_steps, "last_feedback_step": self._step,
            "frozen_reference": self._frozen, "pending_step": self._pending,
            "old_curve_resumed_count": 0, "blocked_old_curve_attempts": self._old_curve_rejected,
            "stop_request": self._stop_request, "first_hold_reference": self._reference_receipt,
            "first_hold_write": self._write_receipt, "first_hold_feedback": self._feedback_receipt,
            "physical_stop_claimed_by_interface": False,
            "reference_selection_scope": "terminate owned fixed closure; retain applied reference",
        }

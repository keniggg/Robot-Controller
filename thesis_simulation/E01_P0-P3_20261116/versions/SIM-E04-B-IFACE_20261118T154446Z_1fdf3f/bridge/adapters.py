"""Adapters for the frozen E04-A records and the shadow-only command journal."""

from collections import namedtuple
from copy import deepcopy

from .contracts import (
    CLOCK_TOLERANCE_S, CONTACT_STATES, MOVEMENT_ADVICE, SHADOW_COMMANDS,
    digest, digest_string, exact, label, number, require, stamp,
)

ROW_KEYS = {
    "archived_visual", "condition", "contact_clock", "decision_step", "fold_id",
    "methods", "robot_observation", "source_group_id", "timestamp_sim", "trial_id",
}
CLOCK_KEYS = {"delivery_step", "delivery_time_s", "source_step", "source_tick", "source_time_s"}
ROBOT_KEYS = {"commanded_gap_m", "delivery_time_s", "joint_limits_ok", "opening_m", "source_time_s", "valid"}
METHOD_KEYS = {"estimate", "advisory"}
ESTIMATE_KEYS = {
    "config_version", "contact_state", "contact_state_id", "decision_time_s", "decision_valid", "input_age_s",
    "left_input_valid", "model_version", "raw_state", "raw_state_scope", "reject_reason",
    "right_input_valid", "score_calibrated", "scores", "slip", "stability",
}
ADVISORY_KEYS = {
    "action_permitted", "contact_score_calibrated", "contact_state", "contact_state_valid",
    "control_config_hash", "controller_mode", "controller_state", "decision_latency_ms", "estimator_id",
    "gate_reasons", "motion_permitted", "observation_age_ms", "proposed_action", "reject_reason", "requested_action",
    "robot_age_ms", "robot_delivery_time_s", "robot_observation_valid", "robot_source_time_s", "safety_gate_status",
    "slip_state_valid", "source_group_id", "stability_state_valid", "tactile_delivery_time_s",
    "tactile_observation_valid", "tactile_source_time_s", "target_localization_valid", "timestamp_sim", "visual_age_ms",
    "visual_delivery_time_s", "visual_observation_valid", "visual_source_time_s",
}
ACTION_MAP = {"STOP_CLOSING": "STOP", "HOLD_POSITION": "HOLD",
              "REQUEST_NEW_OBSERVATION": "REQUEST_NEW_OBSERVATION",
              "ABSTAIN_UNSAFE": "REJECT", "MANUAL_REVIEW_REQUIRED": "FAULT_LATCH"}
KNOWN_ACTIONS = set(ACTION_MAP) | MOVEMENT_ADVICE
COMMAND_KEYS = {
    "command_id", "command_type", "command_created_time", "trial_id", "condition",
    "estimator_id", "decision_step", "source", "execution_mode", "actuation_enabled",
}


class EstimatorAdapter:
    """Validate and project frozen estimator outputs with their causal sample clock."""

    def read(self, raw, clock, time, decision_step):
        exact(raw, ESTIMATE_KEYS, "unexpected_estimator_fields")
        exact(clock, CLOCK_KEYS, "unexpected_contact_clock_fields")
        require(stamp(raw["decision_time_s"]) and abs(raw["decision_time_s"] - time) <= CLOCK_TOLERANCE_S,
                "estimator_decision_clock_mismatch")
        quality = ("decision_valid", "left_input_valid", "right_input_valid", "score_calibrated")
        require(all(type(raw[key]) is bool for key in quality), "malformed_estimator_quality")
        require(raw["score_calibrated"] is False, "uncalibrated_score_promoted")
        require(label(raw["model_version"]) and label(raw["config_version"]), "estimator_version_missing")
        require(raw["slip"] == raw["stability"] == {"valid": False, "value": None},
                "unverified_slip_or_stability_promoted")
        scores = raw["scores"]
        require(scores is None or (isinstance(scores, list) and len(scores) == 4
                and all(number(v) and 0 <= v <= 1 for v in scores) and abs(sum(scores) - 1) <= .0001),
                "malformed_estimator_scores")
        valid = raw["decision_valid"]
        state, state_id, reject = (raw[k] for k in ("contact_state", "contact_state_id", "reject_reason"))
        if valid:
            require(state in CONTACT_STATES and type(state_id) is int and CONTACT_STATES.index(state) == state_id
                    and reject is None and raw["left_input_valid"] and raw["right_input_valid"],
                    "inconsistent_estimator_contact")
        else:
            require(state is None and state_id is None and label(reject), "rejected_estimator_contact_nonnull")
        source, delivery, age = clock["source_time_s"], clock["delivery_time_s"], raw["input_age_s"]
        if source is None:
            require(all(v is None for v in clock.values()) and age is None and not valid,
                    "unavailable_tactile_clock_promoted")
        else:
            src_step, dst_step, tick = (clock[k] for k in ("source_step", "delivery_step", "source_tick"))
            require(stamp(source) and stamp(delivery) and source <= delivery <= time + CLOCK_TOLERANCE_S
                    and all(type(v) is int and v >= 0 for v in (src_step, dst_step, tick))
                    and src_step <= dst_step <= decision_step and number(age)
                    and abs(time - source - age) <= CLOCK_TOLERANCE_S,
                    "noncausal_tactile_clock")
        return {
            "contact_state": state, "decision_valid": valid, "reject_reason": reject,
            "tactile_age_ms": None if age is None else round(age * 1000, 8),
            "estimator_version": raw["model_version"], "score_calibrated": False,
            "slip_valid": False, "stability_valid": False,
            "left_input_valid": raw["left_input_valid"], "right_input_valid": raw["right_input_valid"],
            "tactile_source_time": source, "tactile_delivery_time": delivery,
        }


class DecisionAdapter:
    """Validate the exact upstream recommendation. Interfaces never execute it."""

    def read(self, raw, projected, group, estimator_id, time):
        exact(raw, ADVISORY_KEYS, "unexpected_advisory_fields")
        require(raw["estimator_id"] == estimator_id and raw["source_group_id"] == group
                and stamp(raw["timestamp_sim"]) and abs(raw["timestamp_sim"] - time) <= CLOCK_TOLERANCE_S,
                "advisory_identity_or_clock_mismatch")
        require(raw["controller_mode"] == "SHADOW_EVALUATE", "invalid_upstream_mode")
        require(digest_string(raw["control_config_hash"]), "upstream_config_hash_missing")
        require(raw["proposed_action"] in KNOWN_ACTIONS and raw["requested_action"] in KNOWN_ACTIONS,
                "unrecognized_upstream_advice")
        flag_names = ("action_permitted", "motion_permitted", "contact_state_valid",
                      "contact_score_calibrated", "slip_state_valid", "stability_state_valid")
        require(all(type(raw[k]) is bool for k in flag_names), "invalid_upstream_quality_flag")
        require(not raw["contact_score_calibrated"] and not raw["slip_state_valid"]
                and not raw["stability_state_valid"], "unverified_upstream_prediction_promoted")
        require(not raw["contact_state_valid"] or projected["decision_valid"]
                and raw["contact_state"] == projected["contact_state"], "upstream_advisory_contact_mismatch")
        require(raw["contact_state_valid"] or raw["contact_state"] is None, "invalid_advisory_contact_nonnull")
        require(not raw["motion_permitted"] or raw["action_permitted"]
                and raw["proposed_action"] in MOVEMENT_ADVICE, "invalid_upstream_motion_approval")
        require(isinstance(raw["gate_reasons"], list) and all(label(v) for v in raw["gate_reasons"]),
                "invalid_upstream_gate_reasons")
        return raw["proposed_action"]


class CommandAdapter:
    """A journal-only sink. It has no actuators, buses or execution interface."""

    def __init__(self):
        self.reset()

    def reset(self):
        self.seen = set()
        self.shadow_command_log = []

    def create(self, command_type, created, trial, condition, estimator, step, source):
        require(command_type in SHADOW_COMMANDS and stamp(created), "malformed_shadow_command")
        command = {
            "command_type": command_type, "command_created_time": created, "trial_id": trial,
            "condition": condition, "estimator_id": estimator, "decision_step": step,
            "source": source, "execution_mode": "SHADOW_ONLY", "actuation_enabled": False,
        }
        # The 100 Hz logical decision slot is the idempotency key, independent of output type.
        identity = [trial, condition, estimator, step, created]
        return {"command_id": digest(identity), **command}

    def submit(self, command, received_at, *, watchdog_state="UNKNOWN", fault_state=None):
        exact(command, COMMAND_KEYS, "unexpected_command_fields")
        require(digest_string(command["command_id"]) and command["command_type"] in SHADOW_COMMANDS
                and command["execution_mode"] == "SHADOW_ONLY" and command["actuation_enabled"] is False
                and stamp(command["command_created_time"]), "malformed_shadow_command")
        require(stamp(received_at), "malformed_command_receive_time")
        command_id = command["command_id"]
        reason = None
        if received_at < command["command_created_time"] - CLOCK_TOLERANCE_S:
            reason = "command_receive_before_creation"
        elif command_id in self.seen:
            reason = "duplicate_command_id"
        elif command["command_type"] == "REJECT":
            reason = "request_rejected_by_shadow_gate"
        self.seen.add(command_id)
        receipt = {
            "command_id": command_id,
            "source": command["source"],
            "command_created_time": command["command_created_time"],
            "command_received_time": received_at,
            "shadow_acceptance_time": received_at if reason is None else None,
            "command_accepted_time": None,
            "command_rejected_time": received_at if reason is not None else None,
            "command_executed_time": None,
            "execution_feedback_time": None,
            "feedback_state": "SHADOW_REJECTED" if reason else "SHADOW_LOGGED",
            "physical_feedback": False, "execution_dispatched": False,
            "rejection_reason": reason,
            "watchdog_state": watchdog_state,
            "fault_state": fault_state,
        }
        self.shadow_command_log.append({"command": deepcopy(command), "receipt": deepcopy(receipt)})
        return receipt


class MockBackend:
    """Produce synthetic stage receipts for interface tests, never controlling any model."""

    def __init__(self):
        self.reset()

    def reset(self):
        self.seen = set()
        self.last_receive = None
        self.last_feedback = None

    def receive(self, command, received_at, accepted=True, *, accepted_at=None,
                executed_at=None, feedback_at=None):
        exact(command, COMMAND_KEYS, "unexpected_mock_command_fields")
        require(command["source"] == "software_fixture" and stamp(received_at)
                and stamp(command["command_created_time"]), "mock_backend_accepts_only_labeled_fixtures")
        require(type(accepted) is bool, "invalid_mock_acceptance_flag")
        command_id = command["command_id"]
        error = None
        if command_id in self.seen:
            error = "duplicate_command_id"
        elif self.last_receive is not None and received_at < self.last_receive - CLOCK_TOLERANCE_S:
            error = "mock_receive_time_reversed"
        elif received_at < command["command_created_time"] - CLOCK_TOLERANCE_S:
            error = "command_receive_before_creation"
        elif not accepted:
            error = "mock_rejected"
        elif command["command_type"] in {"REJECT", "FAULT_LATCH"}:
            error = "mock_refuses_nonexecution_fixture"
        else:
            accepted_at = received_at if accepted_at is None else accepted_at
            if not stamp(accepted_at) or accepted_at < received_at - CLOCK_TOLERANCE_S:
                error = "mock_accept_before_receive"
            elif executed_at is not None and (not stamp(executed_at) or executed_at < accepted_at - CLOCK_TOLERANCE_S):
                error = "mock_execution_before_acceptance"
            elif feedback_at is not None:
                if not stamp(feedback_at) or executed_at is None or feedback_at < executed_at - CLOCK_TOLERANCE_S:
                    error = "mock_feedback_before_execution"
                elif self.last_feedback is not None and feedback_at < self.last_feedback - CLOCK_TOLERANCE_S:
                    error = "mock_feedback_time_reversed"
        self.seen.add(command_id)
        if self.last_receive is None or received_at >= self.last_receive:
            self.last_receive = received_at
        if not error and feedback_at is not None:
            self.last_feedback = feedback_at
        return {
            "command_id": command_id, "source": "software_fixture", "physical_feedback": False,
            "execution_dispatched": False,
            "command_created_time": command["command_created_time"], "command_received_time": received_at,
            "shadow_acceptance_time": None,
            "command_accepted_time": None if error else accepted_at,
            "command_rejected_time": received_at if error else None,
            "command_executed_time": None if error else executed_at,
            "execution_feedback_time": None if error else feedback_at,
            "feedback_state": "FIXTURE_REJECTED" if error else "FIXTURE_FEEDBACK" if feedback_at is not None
                              else "FIXTURE_EXECUTED" if executed_at is not None else "FIXTURE_ACCEPTED",
            "rejection_reason": error,
            "watchdog_state": "FIXTURE_NOT_MONITORED", "fault_state": None,
        }

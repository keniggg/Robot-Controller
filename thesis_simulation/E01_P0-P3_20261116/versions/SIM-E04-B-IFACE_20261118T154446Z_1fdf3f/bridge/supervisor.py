"""Pure bridge supervisor for offline SHADOW_ONLY operation."""

from copy import deepcopy

from .adapters import (
    ACTION_MAP, METHOD_KEYS, ROBOT_KEYS, ROW_KEYS, CommandAdapter, DecisionAdapter, EstimatorAdapter,
)
from .certificate import verify_motion_certificate
from .contracts import (
    CLOCK_TOLERANCE_S, ESTIMATORS, LIMIT_TOLERANCE, MOVEMENT_ADVICE, ContractError, check_state, exact,
    label, model_contract, number, require, stamp,
)
from .feedback import FeedbackMonitor

TACTILE_MAX_S = .04
STATE_MAX_S = .08
COMMAND_ACTIVITY_M = .00025
ARCHIVED_COMMAND_MAX_M = .05


class SafetySupervisor:
    """An independent fail-closed advisory gate with no live issuer or executor."""

    def __init__(self, model_audit):
        self.model = deepcopy(model_contract(model_audit))
        self.reset()

    def reset(self):
        self.prior_contact_seen = False
        self.contact_loss_latched = False

    def evaluate(self, upstream, estimate, archived_robot, state, received_at, feedback, certificate, target_scope):
        desired = upstream["proposed_action"]
        positive = desired in MOVEMENT_ADVICE
        requested = upstream["requested_action"]
        # Preserve a diagnostic missing-authority result for attempted positive intent too.
        considered = desired if positive else requested if requested in MOVEMENT_ADVICE else None
        verification = (
            verify_motion_certificate(certificate, self.model, state, considered, target_scope, received_at)
            if considered is not None or certificate is not None else None
        )
        state_age = received_at - state["state_timestamp"]
        source = estimate["tactile_source_time"]
        tactile_current = estimate["decision_valid"] and source is not None and (
            received_at - source <= TACTILE_MAX_S + CLOCK_TOLERANCE_S)
        contact_state = estimate["contact_state"]
        if tactile_current and contact_state == "no_contact" and self.prior_contact_seen:
            self.contact_loss_latched = True
        elif tactile_current and contact_state != "no_contact":
            self.prior_contact_seen = True
        meta = {
            "fault_state": feedback["fault_state"] or ("CONTACT_LOSS_LATCHED" if self.contact_loss_latched else None),
            "contact_loss_latched": self.contact_loss_latched, "robot_feedback_age_ms": round(state_age * 1000, 8),
            "tactile_current_at_receipt": bool(tactile_current), "certificate": verification, "motion_permitted": False,
        }
        if feedback["fault_state"] is not None:
            return "FAULT_LATCH", {**meta, "status": "FAULT_LATCHED", "reason": feedback["fault_state"]}
        if positive:
            return "REJECT", {**meta, "status": "SHADOW_REJECTED", "reason": verification["reason"]}
        mapped = ACTION_MAP[desired]
        if desired == "MANUAL_REVIEW_REQUIRED":
            return mapped, {**meta, "status": "FAULT_LATCHED", "fault_state": meta["fault_state"] or "MANUAL_REVIEW_REQUIRED",
                            "reason": "upstream_requires_manual_review"}
        if mapped == "REJECT":
            return mapped, {**meta, "status": "SHADOW_REJECTED",
                            "reason": upstream["reject_reason"] or estimate["reject_reason"] or "upstream_abstention"}
        if mapped in {"STOP", "HOLD"} and not upstream["action_permitted"]:
            return "REJECT", {**meta, "status": "SHADOW_REJECTED", "reason": "upstream_gate_denied"}
        if mapped == "HOLD":
            blocked = None
            if not tactile_current or contact_state != "bilateral_contact" or not upstream["contact_state_valid"]:
                blocked = "hold_requires_current_bilateral_estimate"
            elif self.contact_loss_latched:
                blocked = "explicit_reset_required_after_contact_loss"
            elif state_age > STATE_MAX_S + CLOCK_TOLERANCE_S:
                blocked = "stale_public_robot_feedback"
            elif not archived_robot["valid"] or not archived_robot["joint_limits_ok"]:
                blocked = "unverified_archived_robot_feedback"
            elif not -LIMIT_TOLERANCE <= archived_robot["commanded_gap_m"] <= ARCHIVED_COMMAND_MAX_M + LIMIT_TOLERANCE:
                blocked = "archived_gap_command_outside_actuator_target_range"
            elif abs(state["gripper_opening_feedback"] - archived_robot["commanded_gap_m"]) > COMMAND_ACTIVITY_M + LIMIT_TOLERANCE:
                blocked = "hold_conflicts_with_archived_gap_command"
            if blocked:
                return "REJECT", {**meta, "status": "SHADOW_REJECTED", "reason": blocked}
        return mapped, {**meta, "status": "SHADOW_LOGGED", "reason": None}


class BridgeSupervisor:
    """Route sealed advice and public feedback to a deterministic shadow log."""

    def __init__(self, model_audit, watchdog_s=.25):
        self.model = deepcopy(model_contract(model_audit))
        self.estimator_adapter = EstimatorAdapter()
        self.decision_adapter = DecisionAdapter()
        self.safety = SafetySupervisor(self.model)
        self.monitor = FeedbackMonitor(watchdog_s)
        self.commands = CommandAdapter()
        self.context = None
        self.last_decision = None

    def reset(self, trial_id, condition, estimator_id):
        require(label(trial_id) and label(condition) and estimator_id in ESTIMATORS,
                "invalid_reset_context")
        self.context = (trial_id, condition, estimator_id)
        self.last_decision = None
        self.safety.reset()
        self.monitor.reset()
        self.commands.reset()

    def poll(self, now):
        return self.monitor.poll(now)

    def process(self, row, state, certificate=None, target_scope=None, received_at=None):
        require(self.context is not None, "explicit_trial_reset_required")
        trial, condition, estimator_id = self.context
        # A usable fallback clock allows malformed inputs to produce an auditable fault record.
        candidate_time = row.get("timestamp_sim") if isinstance(row, dict) else None
        time = candidate_time if stamp(candidate_time) else self.last_decision or 0.0
        receipt_time = time if received_at is None or not stamp(received_at) else received_at
        step = row.get("decision_step") if isinstance(row, dict) else None
        step = step if type(step) is int and step >= 0 else None
        source = "software_fixture" if isinstance(state, dict) and state.get("source") == "software_fixture" else "shadow_replay"
        raw_estimate = raw_advice = projected = public_state = None
        try:
            exact(row, ROW_KEYS, "unexpected_replay_fields")
            require(stamp(candidate_time) and type(step) is int and step >= 0
                    and abs(step * self.model["simulation_dt_s"] - time) <= CLOCK_TOLERANCE_S, "invalid_decision_clock")
            require(row["trial_id"] == trial and row["condition"] == condition and label(row["source_group_id"]),
                    "replay_scope_changed_without_reset")
            require(isinstance(row["methods"], dict) and estimator_id in row["methods"]
                    and set(row["methods"]).issubset(ESTIMATORS), "estimator_not_in_frozen_row")
            method = row["methods"][estimator_id]
            exact(method, METHOD_KEYS, "unexpected_method_fields")
            candidate_estimate, candidate_advice = method["estimate"], method["advisory"]
            projected = self.estimator_adapter.read(candidate_estimate, row["contact_clock"], time, step)
            self.decision_adapter.read(candidate_advice, projected, row["source_group_id"], estimator_id, time)
            raw_estimate, raw_advice = candidate_estimate, candidate_advice
            require(received_at is None or stamp(received_at), "invalid_command_receive_time")
            require(receipt_time >= time - CLOCK_TOLERANCE_S, "command_receive_before_creation")
            require(self.last_decision is None or time > self.last_decision + CLOCK_TOLERANCE_S,
                    "nonmonotone_decision_clock")
            self.last_decision = time
            archived = row["robot_observation"]
            exact(archived, ROBOT_KEYS, "unexpected_archived_robot_fields")
            require(type(archived["valid"]) is bool and type(archived["joint_limits_ok"]) is bool,
                    "invalid_archived_robot_validity")
            if archived["valid"]:
                require(stamp(archived["source_time_s"]) and stamp(archived["delivery_time_s"])
                        and archived["source_time_s"] <= archived["delivery_time_s"] <= time + CLOCK_TOLERANCE_S,
                        "noncausal_archived_robot_clock")
                require(number(archived["opening_m"]) and number(archived["commanded_gap_m"]),
                        "invalid_archived_robot_values")
            check_state(state, self.model)
            require(state["state_timestamp"] <= time + CLOCK_TOLERANCE_S
                    and state["physics_step"] <= step, "future_robot_feedback")
            if archived["valid"] and source == "shadow_replay":
                require(abs(state["state_timestamp"] - archived["source_time_s"]) <= CLOCK_TOLERANCE_S
                        and abs(state["gripper_opening_feedback"] - archived["opening_m"]) <= LIMIT_TOLERANCE,
                        "public_state_differs_from_archived_feedback")
            public_state = state
            self.monitor.poll(receipt_time)
            self.monitor.observe_state(state)
            feedback = self.monitor.poll(receipt_time)
            command_type, gate = self.safety.evaluate(raw_advice, projected, archived, state, receipt_time,
                                                       feedback, certificate, target_scope)
        except (ContractError, TypeError) as exc:
            reason = str(exc) if isinstance(exc, ContractError) else "malformed_interface_value"
            self.monitor.latch(reason)
            feedback = self.monitor.status()
            command_type = "FAULT_LATCH"
            gate = {
                "status": "FAULT_LATCHED", "reason": reason, "fault_state": feedback["fault_state"],
                "motion_permitted": False, "contact_loss_latched": self.safety.contact_loss_latched,
                "robot_feedback_age_ms": None, "tactile_current_at_receipt": False, "certificate": None,
            }
        command = self.commands.create(command_type, time, trial, condition, estimator_id, step, source)
        receipt = self.commands.submit(command, receipt_time, watchdog_state=feedback["watchdog_state"],
                                       fault_state=gate["fault_state"])
        return {
            "source": source, "trial_id": trial, "condition": condition, "estimator_id": estimator_id,
            "timestamp_sim": time, "raw_advisory": raw_advice, "raw_estimate": raw_estimate,
            "estimator": projected, "state": public_state, "safety_gate": gate, "command": command,
            "receipt": receipt, "feedback_monitor": feedback,
            "motion_permitted": False, "execution_mode": "SHADOW_ONLY",
            "actuation_enabled": False, "physics_stepping_enabled": False,
        }

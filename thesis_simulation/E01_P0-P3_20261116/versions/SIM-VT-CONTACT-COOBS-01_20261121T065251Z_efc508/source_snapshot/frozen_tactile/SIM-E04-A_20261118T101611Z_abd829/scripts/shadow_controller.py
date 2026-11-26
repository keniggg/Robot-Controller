"""Offline symbolic grip advice. This module has no actuator or simulation adapter."""
from math import isfinite

ABSTAIN = "ABSTAIN_UNSAFE"
STOP = "STOP_CLOSING"
HOLD = "HOLD_POSITION"
ASK = "REQUEST_NEW_OBSERVATION"
REVIEW = "MANUAL_REVIEW_REQUIRED"
APPROACH = "CONTINUE_APPROACH_ALLOWED"
CLOSE = "CLOSE_SLOW_ALLOWED"
POSITIVE_MOTION = (APPROACH, CLOSE)

PACKET = {"timestamp_sim", "source_group_id", "estimator_id", "controller_mode", "contact", "visual", "robot", "planning"}
CONTACT = {"contact_state", "scores", "score_calibrated", "decision_valid", "reject_reason",
           "left_input_valid", "right_input_valid", "input_age_s", "source_time_s", "delivery_time_s"}
VISUAL = {"observation_valid", "target_localization_valid", "source_time_s", "delivery_time_s"}
ROBOT = {"valid", "joint_limits_ok", "opening_m", "commanded_gap_m", "source_time_s", "delivery_time_s"}
PLAN = {"kinematics_valid", "collision_clear", "scope", "evidence_source", "source_time_s", "delivery_time_s"}
SINGLE = {"left_only_contact", "right_only_contact"}


class InputFault(ValueError):
    pass


def require(ok, reason):
    if not ok:
        raise InputFault(reason)


def numeric(value):
    return (type(value) is int and value.bit_length() < 1024) or (type(value) is float and isfinite(value))


def nonempty(value):
    return type(value) is str and bool(value.strip())


def shape(record, keys, name):
    require(type(record) is dict and set(record) == keys, "invalid_" + name + "_dimensions")


def booleans(record, names, scope):
    require(all(type(record[k]) is bool for k in names), "invalid_" + scope + "_flag")


class ShadowController:
    """One instance per source sequence, with all state reset at a new trial."""

    def __init__(self, protocol, config_sha256):
        require(type(protocol) is dict and protocol.get("study") == "SIM-E04-A", "wrong_research_protocol")
        require(nonempty(config_sha256) and len(config_sha256) == 64
                and all(c in "0123456789abcdef" for c in config_sha256), "invalid_config_hash")
        self.config = protocol
        self.config_hash = config_sha256
        self.timing = protocol["timing"]
        self.limits = protocol["limits"]
        self.quality = protocol["quality"]
        self.eps = self.timing["clock_tolerance_s"]
        self.reset()

    def reset(self):
        self.last_time = None
        self.context = None
        self.contact_seen = False
        self.loss_latched = False
        self.persistence_state = None
        self.persistence_count = 0
        self.persistence_source = None
        self.bilateral_stop_sent = False

    def _clock(self, record, time, name):
        source, delivery = record["source_time_s"], record["delivery_time_s"]
        if source is None and delivery is None:
            return None
        require(numeric(source) and numeric(delivery) and source >= -self.eps,
                "invalid_" + name + "_timestamp")
        require(source <= delivery + self.eps, name + "_source_after_delivery")
        require(delivery <= time + self.eps, "future_" + name + "_delivery")
        return max(0.0, time - source)

    def _validate_packet(self, packet):
        shape(packet, PACKET, "packet")
        time = packet["timestamp_sim"]
        require(numeric(time) and time >= 0, "invalid_decision_timestamp")
        require(self.last_time is None or time > self.last_time + self.eps,
                "nonmonotone_decision_timestamp")
        require(nonempty(packet["source_group_id"]), "invalid_source_group")
        require(nonempty(packet["estimator_id"]) and packet["estimator_id"] in self.config["estimator_ids"],
                "invalid_estimator_id")
        require(nonempty(packet["controller_mode"]) and packet["controller_mode"] in self.config["permitted_modes"],
                "unknown_controller_mode")
        ctx = (packet["source_group_id"], packet["estimator_id"])
        require(self.context is None or ctx == self.context, "context_changed_without_reset")

        c, v, r, p = (packet[k] for k in ("contact", "visual", "robot", "planning"))
        shape(c, CONTACT, "contact")
        shape(v, VISUAL, "visual")
        shape(r, ROBOT, "robot")
        booleans(c, ("score_calibrated", "decision_valid", "left_input_valid", "right_input_valid"), "contact")
        booleans(v, ("observation_valid", "target_localization_valid"), "visual")
        booleans(r, ("valid", "joint_limits_ok"), "robot")
        for k in ("opening_m", "commanded_gap_m"):
            require(r[k] is None or numeric(r[k]), "invalid_robot_" + k)
        require(not c["score_calibrated"], "unexpected_calibrated_score_claim")
        c_state = c["contact_state"]
        require(c_state is None or type(c_state) is str and c_state in self.config["states"],
                "illegal_contact_class")
        require((c["decision_valid"] and c["reject_reason"] is None) or
                (not c["decision_valid"] and nonempty(c["reject_reason"])), "invalid_estimator_rejection_contract")
        require(c["decision_valid"] or c_state is None, "rejected_state_present")
        if c["scores"] is not None:
            scores = c["scores"]
            require(type(scores) is list and len(scores) == self.quality["score_length"] and
                    all(numeric(x) and 0 <= x <= 1 for x in scores) and
                    abs(sum(scores) - 1) <= self.quality["score_sum_tolerance"], "invalid_score_vector")
        elif packet["estimator_id"] != "R0_quality" and c["decision_valid"]:
            raise InputFault("missing_model_score_vector")
        age = self._clock(c, time, "tactile")
        require((age is None and c["input_age_s"] is None) or
                (age is not None and numeric(c["input_age_s"]) and c["input_age_s"] >= 0 and
                 abs(age - c["input_age_s"]) <= self.eps), "tactile_source_age_mismatch")
        va = self._clock(v, time, "visual")
        ra = self._clock(r, time, "robot")
        require(not v["target_localization_valid"] or v["observation_valid"], "localization_without_visual_observation")
        if p is not None:
            shape(p, PLAN, "planning")
            booleans(p, ("kinematics_valid", "collision_clear"), "planning")
            require(nonempty(p["scope"]) and p["scope"] in POSITIVE_MOTION, "invalid_motion_certificate_scope")
            require(nonempty(p["evidence_source"])
                    and p["evidence_source"] in self.config["motion_certificate"]["evidence_sources"],
                    "untrusted_motion_certificate_source")
            pa = self._clock(p, time, "planning")
        else:
            pa = None
        return ctx, age, va, ra, pa

    def _output(self, packet):
        p = packet if type(packet) is dict else {}
        ts = p.get("timestamp_sim")
        return {
            "timestamp_sim": ts if numeric(ts) else None,
            "source_group_id": p.get("source_group_id") if nonempty(p.get("source_group_id")) else None,
            "estimator_id": p.get("estimator_id") if nonempty(p.get("estimator_id")) else None,
            "contact_state": None, "contact_state_valid": False, "contact_score_calibrated": False,
            "visual_observation_valid": False, "tactile_observation_valid": False, "robot_observation_valid": False,
            "target_localization_valid": False, "observation_age_ms": None, "visual_age_ms": None, "robot_age_ms": None,
            "tactile_source_time_s": None, "tactile_delivery_time_s": None,
            "visual_source_time_s": None, "visual_delivery_time_s": None,
            "robot_source_time_s": None, "robot_delivery_time_s": None,
            "controller_mode": p.get("controller_mode") if nonempty(p.get("controller_mode")) else None,
            "requested_action": None, "proposed_action": ABSTAIN, "action_permitted": False, "motion_permitted": False,
            "safety_gate_status": "SAFETY_ABSTAIN", "reject_reason": None, "gate_reasons": [], "decision_latency_ms": None,
            "control_config_hash": self.config_hash, "controller_state": "INPUT_FAULT",
            "slip_state_valid": False, "stability_state_valid": False,
        }

    @staticmethod
    def _choose(output, action, state, gate, reasons=(), requested=None):
        output["requested_action"] = requested if requested is not None else action
        output["proposed_action"] = action
        output["action_permitted"] = action in (STOP, HOLD, APPROACH, CLOSE) and gate == "PERMITTED_ADVISORY"
        output["motion_permitted"] = output["action_permitted"] and action in POSITIVE_MOTION
        output["safety_gate_status"] = gate
        output["gate_reasons"] = list(reasons)
        output["reject_reason"] = reasons[0] if reasons and not output["action_permitted"] else None
        output["controller_state"] = state
        return output

    def _robot_gate(self, robot, age):
        if not robot["valid"] or age is None:
            return "robot_feedback_missing"
        if age > self.timing["robot_max_source_age_s"] + self.eps:
            return "robot_feedback_expired"
        if not robot["joint_limits_ok"]:
            return "joint_limits_invalid"
        if robot["opening_m"] is None or robot["commanded_gap_m"] is None:
            return "public_gripper_feedback_incomplete"
        lo, hi, tol = (self.limits[k] for k in ("opening_min_m", "opening_max_m", "limit_tolerance_m"))
        if not lo - tol <= robot["opening_m"] <= hi + tol:
            return "jaw_opening_out_of_bounds"
        lo, hi = (self.limits[k] for k in ("commanded_gap_min_m", "commanded_gap_max_m"))
        if not lo - tol <= robot["commanded_gap_m"] <= hi + tol:
            return "commanded_gap_out_of_bounds"
        return None

    def _certificate_gate(self, planning, age, desired):
        if planning is None or age is None:
            return ("kinematics_certificate_missing", "collision_certificate_missing")
        if age > self.timing["planning_max_source_age_s"] + self.eps:
            return ("motion_certificate_expired",)
        if planning["scope"] != desired:
            return ("motion_certificate_scope_mismatch",)
        return tuple(
            reason for is_valid, reason in (
                (planning["kinematics_valid"], "kinematics_certificate_failed"),
                (planning["collision_clear"], "collision_certificate_failed"),
            ) if not is_valid)

    def _clear_persistence(self):
        self.persistence_state = None
        self.persistence_source = None
        self.persistence_count = 0
        self.bilateral_stop_sent = False

    def _record_contact(self, state, source):
        if state != self.persistence_state:
            self._clear_persistence()
            self.persistence_state = state
        if self.persistence_source is None or source > self.persistence_source + self.eps:
            self.persistence_count += 1
            self.persistence_source = source

    def _available_tactile(self, c, age):
        reasons = []
        if not c["decision_valid"]:
            reasons.append(c["reject_reason"])
        if age is not None and age > self.timing["tactile_max_source_age_s"] + self.eps:
            reasons.append("tactile_observation_expired")
        if age is None:
            reasons.append("tactile_observation_missing")
        if not c["left_input_valid"] or not c["right_input_valid"]:
            reasons.append("tactile_pair_invalid")
        if c["contact_state"] is None:
            reasons.append("contact_state_unavailable")
        return reasons

    def step(self, packet):
        """Accept one observation-only input. Invalid evidence returns safe symbolic abstention."""
        out = self._output(packet)
        try:
            ctx, age, visual_age, robot_age, plan_age = self._validate_packet(packet)
        except InputFault as exc:
            self._clear_persistence()
            return self._choose(out, ABSTAIN, "INPUT_FAULT", "SAFETY_ABSTAIN", (str(exc),))

        time = packet["timestamp_sim"]
        if self.last_time is not None and time - self.last_time > self.timing["decision_tick_s"] + self.eps:
            self._clear_persistence()
        self.last_time, self.context = time, ctx
        c, v, r, p = (packet[k] for k in ("contact", "visual", "robot", "planning"))
        mode = self.config["permitted_modes"][packet["controller_mode"]]
        visual_fresh = (v["observation_valid"] and visual_age is not None and
                        visual_age <= self.timing["visual_max_source_age_s"] + self.eps)
        target_fresh = visual_fresh and v["target_localization_valid"]
        robot_problem = self._robot_gate(r, robot_age)
        reasons = self._available_tactile(c, age)
        out.update({
            "visual_observation_valid": visual_fresh, "target_localization_valid": target_fresh,
            "tactile_observation_valid": not reasons, "robot_observation_valid": robot_problem is None,
            "observation_age_ms": None if age is None else round(1000 * age, 9),
            "visual_age_ms": None if visual_age is None else round(1000 * visual_age, 9),
            "robot_age_ms": None if robot_age is None else round(1000 * robot_age, 9),
            "tactile_source_time_s": c["source_time_s"], "tactile_delivery_time_s": c["delivery_time_s"],
            "visual_source_time_s": v["source_time_s"], "visual_delivery_time_s": v["delivery_time_s"],
            "robot_source_time_s": r["source_time_s"], "robot_delivery_time_s": r["delivery_time_s"],
            "decision_latency_ms": None if age is None else round(1000 * max(0.0, time - c["delivery_time_s"]), 9),
        })
        if reasons:
            self._clear_persistence()
            return self._choose(out, ABSTAIN, "TACTILE_UNAVAILABLE", "SAFETY_ABSTAIN", reasons)

        state = c["contact_state"]
        out["contact_state"] = state
        out["contact_state_valid"] = True
        self._record_contact(state, c["source_time_s"])
        if state == "bilateral_contact":
            return self._bilateral(out, r, mode, robot_problem)
        if state in SINGLE:
            return self._unilateral(out, r, p, plan_age, mode, robot_problem)
        return self._no_contact(out, p, plan_age, mode, robot_problem, target_fresh)

    def _bilateral(self, out, robot, mode, robot_problem):
        self.contact_seen = True
        was_lost = self.loss_latched
        if not self.bilateral_stop_sent:
            self.bilateral_stop_sent = True
            state = "RECONTACT_BILATERAL_STOP" if was_lost else "BILATERAL_STOP"
            return self._choose(out, STOP, state, "PERMITTED_ADVISORY", ("bilateral_requires_stop_first",))
        reasons = []
        if self.persistence_count < self.quality["independent_packets_to_enable_bilateral_hold"]:
            reasons.append("bilateral_hold_needs_independent_confirmation")
        else:
            self.loss_latched = False
        if not mode["hold"]:
            reasons.append("mode_disallows_hold")
        if robot_problem:
            reasons.append(robot_problem)
        elif abs(robot["commanded_gap_m"] - robot["opening_m"]) > self.limits["commanded_activity_tolerance_m"]:
            reasons.append("public_command_not_at_hold_position")
        if reasons:
            return self._choose(out, STOP, "BILATERAL_STOP", "PERMITTED_ADVISORY", reasons)
        return self._choose(out, HOLD, "BILATERAL_HOLD", "PERMITTED_ADVISORY", ("bilateral_without_stability_claim",))

    def _unilateral(self, out, robot, plan, plan_age, mode, robot_problem):
        self.contact_seen = True
        if self.loss_latched:
            return self._choose(out, REVIEW, "RECONTACT_REVIEW", "MANUAL_REVIEW", ("unilateral_recontact_after_loss",))
        reasons = []
        state = "SINGLE_CONTACT"
        if self.persistence_count < self.quality["independent_packets_to_confirm_unilateral"]:
            reasons.append("unilateral_needs_independent_confirmation")
            state = "SINGLE_CONFIRMING"
        if not mode["close"]:
            reasons.append("mode_disallows_closing")
        if robot_problem:
            reasons.append(robot_problem)
        else:
            margin = self.limits["low_speed_close_margin_m"]
            if robot["opening_m"] <= self.limits["opening_min_m"] + margin:
                reasons.append("insufficient_jaw_travel")
            if robot["commanded_gap_m"] <= self.limits["commanded_gap_min_m"] + margin:
                reasons.append("closing_command_near_limit")
            if abs(robot["opening_m"] - robot["commanded_gap_m"]) > self.limits["commanded_activity_tolerance_m"]:
                reasons.append("active_gripper_command_not_replaced")
        reasons.extend(self._certificate_gate(plan, plan_age, CLOSE))
        if reasons:
            return self._choose(out, ABSTAIN, state, "MOTION_BLOCKED", reasons, requested=CLOSE)
        return self._choose(out, CLOSE, state, "PERMITTED_ADVISORY")

    def _no_contact(self, out, plan, plan_age, mode, robot_problem, target_fresh):
        if self.contact_seen:
            if not self.loss_latched:
                self.loss_latched = True
                return self._choose(out, STOP, "CONTACT_LOSS_STOP", "PERMITTED_ADVISORY", ("loss_after_observed_contact",))
            if target_fresh and robot_problem is None and mode["approach"]:
                return self._choose(out, REVIEW, "CONTACT_LOSS_LATCHED", "MANUAL_REVIEW", ("contact_loss_requires_review",))
            return self._choose(out, ASK, "CONTACT_LOSS_LATCHED", "REOBSERVATION_REQUIRED", ("contact_loss_requires_reobservation",))
        reasons = []
        if not mode["approach"]:
            reasons.append("mode_disallows_approach")
        if not target_fresh:
            reasons.append("motion_grade_target_localization_unavailable")
        if robot_problem:
            reasons.append(robot_problem)
        reasons.extend(self._certificate_gate(plan, plan_age, APPROACH))
        if not target_fresh and mode["approach"]:
            return self._choose(out, ASK, "INITIAL_NO_CONTACT", "REOBSERVATION_REQUIRED", reasons, requested=APPROACH)
        if reasons:
            return self._choose(out, ABSTAIN, "INITIAL_NO_CONTACT", "MOTION_BLOCKED", reasons, requested=APPROACH)
        return self._choose(out, APPROACH, "INITIAL_NO_CONTACT", "PERMITTED_ADVISORY")

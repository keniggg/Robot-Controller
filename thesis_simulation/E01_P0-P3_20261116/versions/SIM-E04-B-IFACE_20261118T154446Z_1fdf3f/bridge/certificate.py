"""Motion-certificate schema and independent fail-closed verification."""

from dataclasses import dataclass, fields

from .contracts import (
    CLOCK_TOLERANCE_S, LIMIT_TOLERANCE, MOVEMENT_ADVICE, ContractError, exact,
    check_state, digest_string, hash_public_state, label, model_contract, number, pair, require, stamp,
)


@dataclass(frozen=True)
class MotionCertificate:
    certificate_id: str
    model_hash: str
    robot_state_hash: str
    action_type: str
    target_scope: str
    valid_from: float
    valid_until: float
    allowed_joint_range: dict
    maximum_joint_velocity: dict
    maximum_gripper_increment: float
    maximum_gripper_velocity: float
    collision_clearance: float
    kinematics_check: bool
    continuous_collision_check: bool
    generation_source: str
    verification_status: str

    @classmethod
    def from_record(cls, record):
        exact(record, {f.name for f in fields(cls)}, "malformed_motion_certificate_fields")
        return cls(**record)


def verify_motion_certificate(certificate, model, state, action, target_scope, now,
                              fixture_clearance_min_m=.005):
    """Check binding and shape. This study has no trusted live certificate issuer."""
    result = {"certificate_id": None, "status": "REJECTED",
              "motion_permitted": False, "verified_for_software_fixture": False,
              "motion_certificate_generation": "unavailable"}
    try:
        require(certificate is not None, "motion_certificate_missing")
        model = model_contract(model)
        check_state(state, model)
        c = MotionCertificate.from_record(certificate) if isinstance(certificate, dict) else certificate
        require(isinstance(c, MotionCertificate) and label(c.certificate_id), "malformed_motion_certificate")
        result["certificate_id"] = c.certificate_id
        require(digest_string(c.model_hash) and c.model_hash == model["model_hash"]
                and c.model_hash == state["model_hash"], "certificate_model_hash_mismatch")
        require(digest_string(c.robot_state_hash) and c.robot_state_hash == hash_public_state(state),
                "certificate_robot_state_hash_mismatch")
        require(action in MOVEMENT_ADVICE and c.action_type == action, "certificate_action_mismatch")
        require(label(target_scope) and c.target_scope == target_scope, "certificate_target_scope_mismatch")
        require(stamp(now) and stamp(c.valid_from) and stamp(c.valid_until) and c.valid_from < c.valid_until,
                "malformed_certificate_time_window")
        require(now >= c.valid_from - CLOCK_TOLERANCE_S, "certificate_not_yet_valid")
        require(now <= c.valid_until + CLOCK_TOLERANCE_S, "certificate_expired")
        require(c.kinematics_check is True, "kinematics_check_missing_or_failed")
        require(c.continuous_collision_check is True and number(c.collision_clearance)
                and c.collision_clearance >= 0, "collision_check_missing_or_failed")
        names = set(model["joint_limits"])
        exact(c.allowed_joint_range, names, "malformed_certificate_joint_ranges")
        exact(c.maximum_joint_velocity, names, "malformed_certificate_joint_velocities")
        for name in names:
            allowed = c.allowed_joint_range[name]
            require(pair(allowed), "malformed_certificate_joint_ranges")
            low, high = model["joint_limits"][name]
            require(low <= allowed[0] <= allowed[1] <= high, "certificate_envelope_exceeds_model_limits")
            require(allowed[0] - LIMIT_TOLERANCE <= state["joint_position"][name] <= allowed[1] + LIMIT_TOLERANCE,
                    "joint_outside_certificate_envelope")
            max_rate = c.maximum_joint_velocity[name]
            require(number(max_rate) and max_rate > 0, "malformed_certificate_joint_velocities")
            require(abs(state["joint_velocity"][name]) <= max_rate + LIMIT_TOLERANCE,
                    "joint_rate_outside_certificate_envelope")
        travel = model["gripper_limits_m"][1] - model["gripper_limits_m"][0]
        require(number(c.maximum_gripper_increment) and 0 < c.maximum_gripper_increment <= travel
                and number(c.maximum_gripper_velocity) and c.maximum_gripper_velocity > 0,
                "malformed_gripper_certificate_envelope")
        require(abs(state["gripper_velocity_feedback"]) <= c.maximum_gripper_velocity + LIMIT_TOLERANCE,
                "gripper_rate_outside_certificate_envelope")
        if action == "CLOSE_SLOW_ALLOWED":
            margin = state["gripper_opening_feedback"] - model["gripper_limits_m"][0]
            require(c.maximum_gripper_increment <= margin + LIMIT_TOLERANCE,
                    "certificate_increment_would_exceed_gripper_limit")
        require(state["source"] == "software_fixture" and c.generation_source == "software_fixture"
                and c.verification_status == "verified_software_fixture", "trusted_certificate_issuer_unavailable")
        require(c.collision_clearance >= fixture_clearance_min_m, "insufficient_software_fixture_clearance")
    except (ContractError, TypeError) as exc:
        result["reason"] = str(exc) if isinstance(exc, ContractError) else "malformed_motion_certificate_value"
    else:
        result.update(status="FIXTURE_CONTRACT_MATCH", verified_for_software_fixture=True,
                      reason="software_fixture_has_no_motion_authority")
    return result


def make_fixture_certificate(state, audit, action_type="CLOSE_SLOW_ALLOWED",
                             target_scope="fixture_target", valid_from=0.0, valid_until=.25, **changes):
    """Build synthetic input used solely to exercise validation paths."""
    model = model_contract(audit)
    values = dict(certificate_id="software_fixture_certificate", model_hash=model["model_hash"],
                  robot_state_hash=hash_public_state(state), action_type=action_type,
                  target_scope=target_scope, valid_from=valid_from, valid_until=valid_until,
                  allowed_joint_range={k: list(v) for k, v in model["joint_limits"].items()},
                  maximum_joint_velocity=dict.fromkeys(model["joint_limits"], .1),
                  maximum_gripper_increment=.001, maximum_gripper_velocity=.01,
                  collision_clearance=.01, kinematics_check=True,
                  continuous_collision_check=True, generation_source="software_fixture",
                  verification_status="verified_software_fixture")
    values.update(changes)
    return MotionCertificate(**values)

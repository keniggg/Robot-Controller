"""Numeric public-state contracts for the shadow-only interface."""

from hashlib import sha256
from math import isfinite, isclose
import json

STATE_KEYS = {
    "sim_time", "physics_step", "joint_position", "joint_velocity",
    "end_effector_pose", "gripper_opening_feedback", "gripper_velocity_feedback",
    "actuator_feedback", "state_timestamp", "state_validity", "model_hash", "source",
}
POSE_KEYS = {"position_m", "quaternion_wxyz", "frame"}
ACTUATOR_KEYS = {"position", "velocity", "command_echo", "effort", "independent_sensor_valid"}
MODEL_KEYS = {"model_hash", "joint_limits", "actuator_joints", "gripper_limits_m", "simulation_dt_s"}
PUBLIC_SOURCES = {"mj_forward_static_restoration", "archived_public_feedback", "software_fixture"}
ESTIMATORS = {"R0_quality", "M0_prototype", "M1_prototype"}
CONTACT_STATES = ("no_contact", "left_only_contact", "right_only_contact", "bilateral_contact")
MOVEMENT_ADVICE = {"CONTINUE_APPROACH_ALLOWED", "CLOSE_SLOW_ALLOWED"}
SHADOW_COMMANDS = {"STOP", "HOLD", "REQUEST_NEW_OBSERVATION", "REJECT", "FAULT_LATCH"}
CLOCK_TOLERANCE_S = 1e-8
LIMIT_TOLERANCE = 1e-6


class ContractError(ValueError):
    """A named and machine-readable input contract violation."""


def require(condition, reason):
    if not condition:
        raise ContractError(reason)


def number(value):
    return type(value) in (int, float) and isfinite(value)


def stamp(value):
    return number(value) and value >= 0


def label(value):
    return isinstance(value, str) and bool(value.strip())


def exact(value, keys, reason):
    require(isinstance(value, dict) and set(value) == keys, reason)


def digest(value):
    return sha256(json.dumps(value, ensure_ascii=False, sort_keys=True, allow_nan=False,
                             separators=(",", ":")).encode("utf-8")).hexdigest()


def digest_string(value):
    return (isinstance(value, str) and len(value) == 64
            and all(char in "0123456789abcdef" for char in value))


def numeric_map(value, keys, reason, allow_unavailable=False):
    if value is None and allow_unavailable:
        return
    exact(value, set(keys), reason)
    require(all(number(item) for item in value.values()), reason)


def pair(value):
    return (type(value) in (list, tuple) and len(value) == 2 and
            all(number(v) for v in value) and value[0] <= value[1])


def model_contract(audit):
    model = audit.get("bridge_contract", audit) if isinstance(audit, dict) else None
    exact(model, MODEL_KEYS, "malformed_model_contract")
    require(digest_string(model["model_hash"]), "malformed_model_hash")
    joints, actuators = model["joint_limits"], model["actuator_joints"]
    require(isinstance(joints, dict) and {"left_finger", "right_finger"}.issubset(joints)
            and all(label(name) and pair(bounds) for name, bounds in joints.items()),
            "malformed_joint_limits")
    require(isinstance(actuators, dict) and set(actuators.values()) == set(joints)
            and len(actuators) == len(joints) and all(label(name) for name in actuators),
            "malformed_actuator_joints")
    require(pair(model["gripper_limits_m"]) and model["gripper_limits_m"][0] >= 0,
            "malformed_gripper_limits")
    require(number(model["simulation_dt_s"]) and model["simulation_dt_s"] > 0, "malformed_simulation_dt")
    return model


def check_state(state, model, *, assert_joints=True, assert_gripper=True):
    exact(state, STATE_KEYS, "unexpected_public_state_fields")
    require(state["source"] in PUBLIC_SOURCES, "unrecognized_feedback_source")
    require(state["state_validity"] is True, "feedback_declared_invalid")
    require(state["model_hash"] == model["model_hash"], "robot_model_hash_mismatch")
    t, s, t_state = state["sim_time"], state["physics_step"], state["state_timestamp"]
    require(stamp(t) and stamp(t_state) and type(s) is int and s >= 0,
            "malformed_state_clock")
    require(abs(t - t_state) <= CLOCK_TOLERANCE_S and
            abs(t - s * model["simulation_dt_s"]) <= CLOCK_TOLERANCE_S,
            "inconsistent_state_clock")
    q, dq = state["joint_position"], state["joint_velocity"]
    numeric_map(q, model["joint_limits"], "malformed_joint_positions")
    numeric_map(dq, model["joint_limits"], "malformed_joint_velocities")
    if assert_joints:
        require(all(low - LIMIT_TOLERANCE <= q[name] <= high + LIMIT_TOLERANCE
                    for name, (low, high) in model["joint_limits"].items()), "joint_limit_exceeded")
    pose = state["end_effector_pose"]
    exact(pose, POSE_KEYS, "malformed_end_effector_pose")
    require(isinstance(pose["position_m"], list) and len(pose["position_m"]) == 3
            and all(number(v) for v in pose["position_m"]), "malformed_end_effector_position")
    quat = pose["quaternion_wxyz"]
    require(isinstance(quat, list) and len(quat) == 4 and all(number(v) for v in quat)
            and abs(sum(v * v for v in quat) - 1) <= 1e-5 and pose["frame"] == "Link6",
            "malformed_end_effector_orientation")
    opening, rate = state["gripper_opening_feedback"], state["gripper_velocity_feedback"]
    require(number(opening) and number(rate), "malformed_gripper_feedback")
    if assert_gripper:
        low, high = model["gripper_limits_m"]
        require(low - LIMIT_TOLERANCE <= opening <= high + LIMIT_TOLERANCE, "gripper_limit_exceeded")
    require(isclose(opening, q["right_finger"] - q["left_finger"], rel_tol=0, abs_tol=LIMIT_TOLERANCE)
            and isclose(rate, dq["right_finger"] - dq["left_finger"], rel_tol=0, abs_tol=LIMIT_TOLERANCE),
            "inconsistent_gripper_travel_feedback")
    actuator = state["actuator_feedback"]
    exact(actuator, ACTUATOR_KEYS, "malformed_actuator_feedback")
    numeric_map(actuator["position"], model["actuator_joints"], "malformed_actuator_positions", True)
    numeric_map(actuator["velocity"], model["actuator_joints"], "malformed_actuator_velocities", True)
    require(actuator["command_echo"] is None and actuator["effort"] is None
            and actuator["independent_sensor_valid"] is False, "unavailable_feedback_promoted")
    return state


def hash_public_state(state):
    exact(state, STATE_KEYS, "unexpected_public_state_fields")
    try:
        return digest(state)
    except (ValueError, TypeError) as exc:
        raise ContractError("unhashable_public_state") from exc


def make_fixture_state(audit, time, positions=None, velocities=None):
    """Construct a typed software fixture; this function supplies no physical evidence."""
    model = model_contract(audit)
    q = {key: (min(max(0., low), high) if key not in ("left_finger", "right_finger") else
               (-.01 if key == "left_finger" else .01))
         for key, (low, high) in model["joint_limits"].items()}
    dq = dict.fromkeys(q, 0.0)
    q.update(positions or {})
    dq.update(velocities or {})
    return {
        "sim_time": time,
        "physics_step": round(time / model["simulation_dt_s"]),
        "state_timestamp": time,
        "state_validity": True,
        "model_hash": model["model_hash"],
        "source": "software_fixture",
        "joint_position": q,
        "joint_velocity": dq,
        "end_effector_pose": {"position_m": [0.0, 0.0, 0.0],
                              "quaternion_wxyz": [1.0, 0.0, 0.0, 0.0], "frame": "Link6"},
        "gripper_opening_feedback": q["right_finger"] - q["left_finger"],
        "gripper_velocity_feedback": dq["right_finger"] - dq["left_finger"],
        "actuator_feedback": {
            "position": {a: q[j] for a, j in model["actuator_joints"].items()},
            "velocity": {a: dq[j] for a, j in model["actuator_joints"].items()},
            "command_echo": None, "effort": None, "independent_sensor_valid": False,
        },
    }

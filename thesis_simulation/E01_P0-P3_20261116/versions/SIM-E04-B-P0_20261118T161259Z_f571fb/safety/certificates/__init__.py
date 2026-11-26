"""Independent, non-authorizing SIM-E04-B-P0 certificate preflight."""

from __future__ import annotations

from dataclasses import asdict, dataclass, fields
from hashlib import sha256
import json
from math import isfinite
from pathlib import Path


CHECKER_VERSION = "SIM-E04-B-P0.motion-certificate/1"
ISSUER_ID = "SIM-E04-B-P0.offline-preflight"
JOINTS = tuple(f"Joint{i}" for i in range(1, 7)) + ("left_finger", "right_finger")
POLICY = {
    "schema_version": 1,
    "motion_authority": False,
    "certificate_generation": "unavailable",
    "trusted_live_issuer": None,
    "time_window": "valid_from <= now < valid_until",
    "target_sources": ["scenario_config_target", "software_fixture"],
    "action_types": [
        "NO_PAYLOAD_JOINT_PATH", "NO_PAYLOAD_GRIPPER_PATH",
        "CONTINUE_APPROACH_ALLOWED", "CLOSE_SLOW_ALLOWED",
    ],
    "completeness": "Every current check and exact binding must independently revalidate.",
    "hash_role": "SHA-256 content integrity and lineage, no authentication or digital signature.",
}
REQUEST_FIELDS = {
    "model_package_hash", "scene", "start_state", "target_state", "action_type",
    "target_scope", "path", "gripper_opening_bounds_m",
}
CHECKS = ("kinematics", "collision", "dynamics")


def canonical_sha256(record):
    encoded = json.dumps(record, sort_keys=True, separators=(",", ":"),
                         ensure_ascii=False, allow_nan=False).encode("utf-8")
    return sha256(encoded).hexdigest()


def checker_source_files():
    """Hash only this isolated checker and its static provider sources."""
    safety = Path(__file__).resolve().parents[1]
    root = safety.parent
    sources = {Path(__file__).resolve()}
    for name in ("kinematics_checker", "collision_checker"):
        sources.update((safety / name).rglob("*.py"))
    if (safety / "dynamics.py").is_file():
        sources.add(safety / "dynamics.py")
    return {
        str(path.relative_to(root)): sha256(path.read_bytes()).hexdigest()
        for path in sorted(sources)
    }


def _digest(value):
    try:
        return canonical_sha256(value)
    except (ValueError, TypeError, OverflowError, RecursionError):
        return None


def _finite(value):
    try:
        return type(value) in (int, float) and isfinite(value)
    except OverflowError:
        return False


def _record(value):
    return value if isinstance(value, dict) else {}


def _text(value):
    return isinstance(value, str) and bool(value.strip())


def _hex_digest(value):
    return (isinstance(value, str) and len(value) == 64
            and all(ch in "0123456789abcdef" for ch in value))


def _vector(value, length):
    return isinstance(value, (tuple, list)) and len(value) == length and all(map(_finite, value))


def _pair(value, nonnegative=False):
    return (_vector(value, 2) and value[0] <= value[1]
            and (not nonnegative or value[0] >= 0))


def _joint_values(values):
    return (isinstance(values, dict) and values.keys() == set(JOINTS)
            and all(map(_finite, values.values())))


def _joint_bounds(value):
    if (isinstance(value, dict) and value.keys() == set(JOINTS)
            and all(_pair(bounds) for bounds in value.values())):
        return {name: list(bounds) for name, bounds in value.items()}
    return None


def _request_errors(request):
    if not isinstance(request, dict) or set(request) != REQUEST_FIELDS:
        return ["request_fields_missing_or_unexpected"]
    errors = []
    model = request["model_package_hash"]
    scene = request["scene"]
    start = _record(request["start_state"])
    target = _record(request["target_state"])
    opening = request["gripper_opening_bounds_m"]
    if not _hex_digest(model):
        errors.append("model_package_hash_missing_or_invalid")
    if not isinstance(scene, dict) or not scene or _digest(scene) is None:
        errors.append("scene_missing_or_invalid")
    if "model_package_hash" in _record(scene) and scene["model_package_hash"] != model:
        errors.append("scene_model_package_hash_mismatch")
    start_time = start.get("state_timestamp")
    if (start.get("state_validity") is not True or not _finite(start_time)
            or start_time < 0 or not _joint_values(start.get("joint_position"))
            or not _joint_values(start.get("joint_velocity")) or _digest(start) is None):
        errors.append("start_state_missing_or_invalid")
    if start.get("model_hash") != model:
        errors.append("start_state_model_hash_mismatch")
    quaternion = target.get("quaternion_wxyz")
    if (target.get("source") not in POLICY["target_sources"]
            or target.get("frame") != "world" or target.get("body") != "Link6"
            or not _vector(target.get("position_m"), 3)
            or not _vector(quaternion, 4)
            or any(abs(value) > 1.000001 for value in quaternion)
            or abs(sum(value * value for value in quaternion) - 1) > 1e-6
            or _digest(target) is None):
        errors.append("target_state_missing_invalid_or_uncertain")
    if request["action_type"] not in POLICY["action_types"]:
        errors.append("action_type_missing_or_unsupported")
    if not _text(request["target_scope"]):
        errors.append("target_scope_missing_or_invalid")
    if not _pair(opening, nonnegative=True):
        errors.append("gripper_opening_bounds_missing_or_invalid")
    if not _valid_path(request["path"], start.get("joint_position")):
        errors.append("path_missing_invalid_or_not_anchored")
    return errors


def _valid_path(path, initial_position):
    if not isinstance(path, list) or len(path) < 2:
        return False
    previous_time = -1.0
    for index, point in enumerate(path):
        if (not isinstance(point, dict) or set(point) != {"time_s", "joint_position"}
                or not _finite(point["time_s"]) or point["time_s"] <= previous_time
                or not _joint_values(point["joint_position"])):
            return False
        if index == 0 and (point["time_s"] != 0 or point["joint_position"] != initial_position):
            return False
        previous_time = point["time_s"]
    return True


def _binding_values(request):
    request = _record(request)
    opening = request.get("gripper_opening_bounds_m")
    return {
        "model_package_hash": request.get("model_package_hash"),
        "scene_hash": _digest(request.get("scene")) if request.get("scene") is not None else None,
        "start_state_hash": _digest(request.get("start_state")) if request.get("start_state") is not None else None,
        "target_state_hash": _digest(request.get("target_state")) if request.get("target_state") is not None else None,
        "path_hash": _digest(request.get("path")) if request.get("path") is not None else None,
        "action_type": request.get("action_type"),
        "target_scope": request.get("target_scope"),
        "gripper_opening_bounds": list(opening) if _pair(opening, nonnegative=True) else None,
    }


def _clock_window(valid_from, valid_until):
    return _finite(valid_from) and _finite(valid_until) and 0 <= valid_from < valid_until


@dataclass(frozen=True)
class MotionCertificate:
    """A schema-compatible audit draft with no authority to permit motion."""

    certificate_id: str | None
    model_package_hash: str | None
    scene_hash: str | None
    start_state_hash: str | None
    target_state_hash: str | None
    action_type: str | None
    target_scope: str | None
    path_hash: str | None
    checker_version: str
    checker_code_hash: str
    valid_from: float | None
    valid_until: float | None
    joint_position_bounds: dict | None
    joint_velocity_bounds: dict | None
    joint_acceleration_bounds: dict | None
    gripper_opening_bounds: list | None
    gripper_velocity_bounds: list | None
    minimum_collision_clearance: float | None
    collision_uncertainty_margin: float | None
    kinematics_status: str
    continuous_collision_status: str
    dynamics_status: str
    issuer_id: str
    verification_status: str
    clock_domain: str
    check_receipt_hashes: dict
    policy_hash: str
    blocked_reasons: list
    motion_permitted: bool

    def to_record(self):
        return asdict(self)


def _check_statuses(checks, bindings):
    summaries = {name: _record(value).get("status") for name, value in checks.items()}
    errors = []
    for name, status in summaries.items():
        check = _record(checks[name])
        checked_bindings = (("model_package_hash", "scene_hash", "start_state_hash", "path_hash")
                            if name == "collision" else ("model_package_hash", "start_state_hash", "path_hash"))
        if name == "kinematics":
            checked_bindings += ("target_state_hash", "gripper_opening_bounds")
        if not _text(status) or _digest(check) is None:
            summaries[name] = "UNAVAILABLE"
        elif any(key not in check or check[key] != bindings[key] for key in checked_bindings):
            summaries[name] = "BINDING_MISMATCH"
        if summaries[name] != "PASS":
            errors.append(f"{name}_check_not_pass")
    return summaries, errors


def _optional_number(receipt, field):
    value = receipt.get(field)
    return value if _finite(value) else None


def _build(request, kin, col, dyn, *, valid_from, valid_until):
    errors = _request_errors(request)
    values = _binding_values(request)
    checks = dict(zip(CHECKS, (kin, col, dyn)))
    statuses, issues = _check_statuses(checks, values)
    errors.extend(issues)
    kinematics, collision, dynamics = map(_record, (kin, col, dyn))
    collision_bound = statuses["collision"] not in {"UNAVAILABLE", "BINDING_MISMATCH"}
    minimum_clearance = _optional_number(collision, "minimum_collision_clearance") if collision_bound else None
    uncertainty = _optional_number(collision, "collision_uncertainty_margin") if collision_bound else None
    if (statuses["collision"] == "PASS"
            and (minimum_clearance is None or uncertainty is None
                 or uncertainty < 0 or minimum_clearance <= uncertainty)):
        statuses["collision"] = "INSUFFICIENT_CLEARANCE_EVIDENCE"
        errors.append("collision_clearance_or_uncertainty_invalid")
    kinematics_bound = statuses["kinematics"] not in {"UNAVAILABLE", "BINDING_MISMATCH"}
    position = _joint_bounds(kinematics.get("joint_position_bounds")) if kinematics_bound else None
    if statuses["kinematics"] == "PASS" and position is None:
        statuses["kinematics"] = "BOUNDS_MISSING"
        errors.append("joint_position_bounds_missing")
    velocity = _joint_bounds(dynamics.get("joint_velocity_bounds"))
    acceleration = _joint_bounds(dynamics.get("joint_acceleration_bounds"))
    gripper_rate = dynamics.get("gripper_velocity_bounds")
    gripper_rate = list(gripper_rate) if _pair(gripper_rate) else None
    if statuses["dynamics"] == "PASS" and any(bound is None for bound in (velocity, acceleration, gripper_rate)):
        statuses["dynamics"] = "BOUNDS_MISSING"
        errors.append("dynamics_bounds_missing")
    if not _clock_window(valid_from, valid_until):
        errors.append("validity_window_missing_or_invalid")
        valid_from = valid_until = None
    values = {key: value if _digest(value) is not None else None
              for key, value in values.items()}
    is_software_fixture = (
        _record(_record(request).get("start_state")).get("source") == "software_fixture"
        and _record(_record(request).get("target_state")).get("source") == "software_fixture"
        and all(_record(check).get("evidence_scope") == "software_fixture" for check in checks.values())
    )
    fixture_match = is_software_fixture and not errors
    reasons = errors + ["trusted_live_issuer_unavailable", "p0_motion_authority_disabled"]
    values.update(
        checker_version=CHECKER_VERSION, checker_code_hash=canonical_sha256(checker_source_files()),
        valid_from=valid_from, valid_until=valid_until,
        joint_position_bounds=position,
        joint_velocity_bounds=velocity if statuses["dynamics"] == "PASS" else None,
        joint_acceleration_bounds=acceleration if statuses["dynamics"] == "PASS" else None,
        gripper_velocity_bounds=gripper_rate if statuses["dynamics"] == "PASS" else None,
        minimum_collision_clearance=minimum_clearance,
        collision_uncertainty_margin=uncertainty,
        kinematics_status=statuses["kinematics"], continuous_collision_status=statuses["collision"],
        dynamics_status=statuses["dynamics"], issuer_id=ISSUER_ID,
        verification_status="NON_AUTHORIZING_FIXTURE_DRAFT" if fixture_match else "BLOCKED_NON_AUTHORIZING",
        clock_domain="software_fixture_clock_s" if is_software_fixture else "offline_diagnostic_clock_s",
        check_receipt_hashes={name: _digest(check) if check is not None else None for name, check in checks.items()},
        policy_hash=canonical_sha256(POLICY), blocked_reasons=reasons, motion_permitted=False,
    )
    return MotionCertificate(certificate_id=canonical_sha256(values), **values)


def preflight(request, kinematics, collision, dynamics, *, checked_at, valid_for_s):
    """Build a blocked diagnostic record or an explicitly non-authorizing fixture draft."""
    valid_until = checked_at + valid_for_s if _finite(checked_at) and _finite(valid_for_s) else None
    return _build(request, kinematics, collision, dynamics, valid_from=checked_at, valid_until=valid_until)


def verify(record, request, kinematics, collision, dynamics, *, now):
    """Revalidate current evidence. No return value in P0 authorizes motion."""
    result = {
        "status": "REJECTED", "motion_permitted": False,
        "motion_certificate_generation": "unavailable", "certificate_id": None,
    }

    def reject(reason):
        return {**result, "reason": reason}

    if record is None:
        return reject("motion_certificate_missing")
    if isinstance(record, MotionCertificate):
        record = record.to_record()
    if not isinstance(record, dict) or set(record) != {item.name for item in fields(MotionCertificate)}:
        return reject("motion_certificate_fields_malformed")
    if record["motion_permitted"] is not False or record["issuer_id"] != ISSUER_ID:
        return reject("unauthorized_issuer_or_motion_claim")
    supplied_id = record["certificate_id"]
    if not _hex_digest(supplied_id) or supplied_id != _digest(
            {key: value for key, value in record.items() if key != "certificate_id"}):
        return reject("certificate_content_hash_mismatch")
    result["certificate_id"] = supplied_id
    if not _finite(now) or not _clock_window(record["valid_from"], record["valid_until"]):
        return reject("validity_clock_or_window_invalid")
    if now < record["valid_from"]:
        return reject("certificate_not_yet_valid")
    if now >= record["valid_until"]:
        return reject("certificate_expired")
    errors = _request_errors(request)
    if errors:
        return reject(errors[0])
    for key, expected in _binding_values(request).items():
        if record[key] != expected:
            return reject(f"certificate_{key}_mismatch")
    current = _build(request, kinematics, collision, dynamics,
                     valid_from=record["valid_from"], valid_until=record["valid_until"])
    if record["checker_version"] != current.checker_version or record["checker_code_hash"] != current.checker_code_hash:
        return reject("checker_version_or_code_changed")
    if record["policy_hash"] != current.policy_hash:
        return reject("checker_policy_changed")
    if record["certificate_id"] != current.certificate_id:
        return reject("check_evidence_changed_or_missing")
    fixture = current.verification_status == "NON_AUTHORIZING_FIXTURE_DRAFT"
    return {**result, "status": "NON_AUTHORIZING_FIXTURE_MATCH" if fixture else "BLOCKED",
            "reason": "software_fixture_has_no_motion_authority" if fixture else "trusted_preflight_gates_unavailable",
            "blocked_reasons": list(current.blocked_reasons)}

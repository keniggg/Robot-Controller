"""Build the bounded P0 audit draft and exercise certificate invalidation."""

import argparse
from copy import deepcopy
import json
from pathlib import Path
import sys

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from safety.certificates import (
    CHECKER_VERSION, ISSUER_ID, JOINTS, POLICY, canonical_sha256, checker_source_files,
    preflight, verify,
)


def fixture_inputs():
    """All coordinates, rates and collision quantities here are constructed."""
    model_hash = "a" * 64
    position = dict.fromkeys(JOINTS, 0.0)
    position.update(left_finger=-0.01, right_finger=0.01)
    request = {
        "model_package_hash": model_hash,
        "scene": {"model_package_hash": model_hash, "name": "software_fixture"},
        "start_state": {
            "model_hash": model_hash, "state_validity": True, "state_timestamp": 2.0,
            "joint_position": position, "joint_velocity": dict.fromkeys(JOINTS, 0.0),
            "source": "software_fixture",
        },
        "target_state": {
            "source": "software_fixture", "frame": "world", "body": "Link6",
            "position_m": [0.0, 0.0, 0.0], "quaternion_wxyz": [1.0, 0.0, 0.0, 0.0],
        },
        "action_type": "NO_PAYLOAD_JOINT_PATH",
        "target_scope": "software_fixture",
        "path": [
            {"time_s": 0.0, "joint_position": dict(position)},
            {"time_s": 0.25, "joint_position": {**position, "Joint1": 0.001}},
        ],
        "gripper_opening_bounds_m": [0.0, 0.05],
    }
    checked = {
        "status": "PASS",
        "model_package_hash": model_hash,
        "start_state_hash": canonical_sha256(request["start_state"]),
        "path_hash": canonical_sha256(request["path"]),
        "evidence_scope": "software_fixture",
    }
    kin = {
        **checked, "target_state_hash": canonical_sha256(request["target_state"]),
        "gripper_opening_bounds": request["gripper_opening_bounds_m"],
        "joint_position_bounds": {name: [-1.0, 1.0] for name in JOINTS},
    }
    col = {
        **checked, "scene_hash": canonical_sha256(request["scene"]),
        "minimum_collision_clearance": 0.010, "collision_uncertainty_margin": 0.002,
    }
    dyn = {
        **checked,
        "joint_velocity_bounds": {name: [-0.10, 0.10] for name in JOINTS},
        "joint_acceleration_bounds": {name: [-0.20, 0.20] for name in JOINTS},
        "gripper_velocity_bounds": [-0.01, 0.01],
    }
    return request, kin, col, dyn


def invalidation_cases():
    def request_change(callback):
        changed = deepcopy(request)
        callback(changed)
        return changed

    def change_model(changed):
        changed["model_package_hash"] = "b" * 64
        changed["scene"]["model_package_hash"] = "b" * 64
        changed["start_state"]["model_hash"] = "b" * 64

    request, kin, col, dyn = fixture_inputs()
    record = preflight(request, kin, col, dyn, checked_at=2.0, valid_for_s=0.25)
    at = 2.125
    checks = [
        ("fixture_match", "全部输入一致", "NON_AUTHORIZING_FIXTURE_MATCH",
         verify(record, request, kin, col, dyn, now=at)),
        ("model_changed", "模型变更", "certificate_model_package_hash_mismatch",
         verify(record, request_change(change_model), kin, col, dyn, now=at)),
        ("scene_changed", "场景变更", "certificate_scene_hash_mismatch",
         verify(record, request_change(lambda item: item["scene"].update(name="changed")),
                kin, col, dyn, now=at)),
        ("state_changed", "公开状态变更", "certificate_start_state_hash_mismatch",
         verify(record, request_change(lambda item: item["start_state"].update(state_timestamp=2.01)),
                kin, col, dyn, now=at)),
        ("target_changed", "运动目标变更", "certificate_target_state_hash_mismatch",
         verify(record, request_change(lambda item: item["target_state"]["position_m"].__setitem__(0, 0.01)),
                kin, col, dyn, now=at)),
        ("path_changed", "路径变更", "certificate_path_hash_mismatch",
         verify(record, request_change(lambda item: item["path"][-1].update(time_s=0.30)),
                kin, col, dyn, now=at)),
        ("expiry", "有效期结束", "certificate_expired",
         verify(record, request, kin, col, dyn, now=2.25)),
        ("collision_failed", "碰撞检查失败", "check_evidence_changed_or_missing",
         verify(record, request, kin, {**col, "status": "COLLISION"}, dyn, now=at)),
        ("kinematics_failed", "运动学检查失败", "check_evidence_changed_or_missing",
         verify(record, request, {**kin, "status": "REJECT"}, col, dyn, now=at)),
        ("dynamics_missing", "动态证据缺失", "check_evidence_changed_or_missing",
         verify(record, request, kin, col, None, now=at)),
        ("request_missing", "必要输入缺失", "request_fields_missing_or_unexpected",
         verify(record, request_change(lambda item: item.pop("path")), kin, col, dyn, now=at)),
        ("certificate_missing", "证书缺失", "motion_certificate_missing",
         verify(None, request, kin, col, dyn, now=at)),
    ]
    return {
        "evidence_scope": "software_fixture",
        "physical_trials": 0,
        "positive_motion_permissions": sum(item["motion_permitted"] for _, _, _, item in checks),
        "case_count": len(checks),
        "cases": [
            {
                "case_id": case_id, "condition_zh": label, "expected_status_or_reason": expected,
                "observed_status": item["status"], "observed_reason": item["reason"],
                "motion_permitted": item["motion_permitted"],
                "passed": expected in (item["status"], item["reason"]) and item["motion_permitted"] is False,
            }
            for case_id, label, expected, item in checks
        ],
    }


SCHEMA_GROUPS = [
    {"group": "identity_scope", "group_zh": "证书标识与范围", "fields": [
        "certificate_id", "issuer_id", "action_type", "target_scope", "checker_version",
    ]},
    {"group": "content_binding", "group_zh": "证据内容绑定", "fields": [
        "model_package_hash", "scene_hash", "start_state_hash", "target_state_hash",
        "path_hash", "checker_code_hash", "policy_hash", "check_receipt_hashes",
    ]},
    {"group": "time", "group_zh": "校验时间窗口", "fields": [
        "clock_domain", "valid_from", "valid_until",
    ]},
    {"group": "bounds", "group_zh": "位置、动态与碰撞边界", "fields": [
        "joint_position_bounds", "joint_velocity_bounds", "joint_acceleration_bounds",
        "gripper_opening_bounds", "gripper_velocity_bounds", "minimum_collision_clearance",
        "collision_uncertainty_margin",
    ]},
    {"group": "status", "group_zh": "独立检查与结论", "fields": [
        "kinematics_status", "continuous_collision_status", "dynamics_status",
        "verification_status", "blocked_reasons", "motion_permitted",
    ]},
]


def json_read(path):
    with path.open(encoding="utf-8") as stream:
        return json.load(stream)


def json_write(path, record):
    path.parent.mkdir(parents=True, exist_ok=True)
    with path.open("x", encoding="utf-8") as stream:
        json.dump(record, stream, ensure_ascii=False, indent=2, allow_nan=False)
        stream.write("\n")


def check_binding(request):
    return {
        "model_package_hash": request["model_package_hash"],
        "start_state_hash": canonical_sha256(request["start_state"]),
        "path_hash": canonical_sha256(request["path"]),
    }


def with_confirmed_binding(check, bindings, evidence_scope):
    for field, expected in bindings.items():
        if field in check and check[field] != expected:
            raise RuntimeError(f"{evidence_scope}: {field} mismatch")
    return {**check, **bindings, "evidence_scope": evidence_scope}


def run(root):
    from safety.collision_checker import FrozenCollisionChecker
    from safety.dynamics import evaluate_dynamics
    from safety.kinematics_checker import FrozenRobot, KinematicsChecker

    paths = {
        "frozen_model": "models/carton_proxy/model.xml",
        "kinematics_request": "kinematics/scenario_request.json",
        "kinematics_result": "kinematics/scenario_result.json",
        "collision_scene": "configs/collision_scene.json",
        "dynamics_result": "results/dynamics_analysis.json",
    }
    scenario = json_read(root / paths["kinematics_request"])
    scene = json_read(root / paths["collision_scene"])
    request = {
        "model_package_hash": scenario["public_state"]["model_hash"], "scene": scene,
        "start_state": scenario["public_state"], "target_state": scenario["target"],
        "action_type": "NO_PAYLOAD_JOINT_PATH",
        "target_scope": "frozen_model_offline_scenario",
        "path": scenario["path"],
        "gripper_opening_bounds_m": scenario["opening_bounds_m"],
    }
    robot = FrozenRobot((root / paths["frozen_model"]).parent, request["model_package_hash"])
    kin = KinematicsChecker(robot).evaluate(
        request["start_state"], request["path"], request["target_state"], request["gripper_opening_bounds_m"],
    )
    if canonical_sha256(kin) != canonical_sha256(json_read(root / paths["kinematics_result"])):
        raise RuntimeError("stored and fresh independent kinematics evidence differ")
    confirmed = check_binding(request)
    kin = with_confirmed_binding(kin, {
        **confirmed, "target_state_hash": canonical_sha256(request["target_state"]),
        "gripper_opening_bounds": request["gripper_opening_bounds_m"],
    }, "frozen_model_static_kinematics")
    col = FrozenCollisionChecker(robot, scene).evaluate(request["start_state"], request["path"])
    expected_collision = {**confirmed, "scene_hash": canonical_sha256(scene)}
    differing = [name for name, value in expected_collision.items() if col.get(name) != value]
    if differing:
        raise RuntimeError(f"independent collision receipt binding differs: {', '.join(differing)}")
    col = {**col, "evidence_scope": "frozen_model_offline_geometry"}
    dyn = evaluate_dynamics(robot, request["start_state"], request["path"])
    prior_dyn = json_read(root / paths["dynamics_result"])["preflight_check"]
    if canonical_sha256(dyn) != canonical_sha256(prior_dyn):
        raise RuntimeError("stored and fresh dynamic analysis evidence differ")
    dyn = with_confirmed_binding(dyn, confirmed, "frozen_model_static_dynamics_analysis")
    start = request["start_state"]["state_timestamp"]
    record = preflight(request, kin, col, dyn, checked_at=start, valid_for_s=0.25)
    matching = verify(record, request, kin, col, dyn, now=start)
    expired = verify(record, request, kin, col, dyn, now=record.valid_until)
    cases = invalidation_cases()
    if (not all(item["passed"] for item in cases["cases"]) or matching["status"] != "BLOCKED"
            or expired["reason"] != "certificate_expired" or record.motion_permitted):
        raise RuntimeError("motion-certificate fail-closed evidence inconsistent")
    json_write(root / "certificates/preflight_request.json", request)
    json_write(root / "certificates/preflight_evidence.json", {
        "inputs": paths, "kinematics": kin, "collision": col, "dynamics": dyn,
    })
    json_write(root / "certificates/preflight_record.json", record.to_record())
    json_write(root / "certificates/schema.json", {
        "source": "implemented_schema",
        "schema_version": CHECKER_VERSION,
        "field_groups": SCHEMA_GROUPS,
        "field_values": record.to_record(),
        "issuer_kind": "offline audit companion",
        "trusted_live_issuer": POLICY["trusted_live_issuer"],
        "content_hash_definition": POLICY["hash_role"],
        "source_file_sha256": checker_source_files(),
        "validity_policy": POLICY["time_window"],
        "field_units": {
            "joint_position_bounds": "rad hinges, m fingers",
            "joint_velocity_bounds": "rad/s hinges, m/s fingers",
            "joint_acceleration_bounds": "rad/s² hinges, m/s² fingers",
            "gripper_opening_bounds": "m",
            "gripper_velocity_bounds": "m/s",
            "minimum_collision_clearance": "m",
            "collision_uncertainty_margin": "m",
            "valid_from": "s in declared offline clock",
            "valid_until": "s in declared offline clock",
        },
    })
    json_write(root / "certificates/invalidation_cases.json", cases)
    json_write(root / "results/certificate_preflight.json", {
        "status": "BLOCKED",
        "motion_certificate_generation": "unavailable",
        "trusted_live_issuer": None,
        "diagnostic_issuer_id": ISSUER_ID,
        "matched_current_blocked_draft": matching,
        "expired_draft_rejection": expired,
        "kinematics_status": record.kinematics_status,
        "continuous_collision_status": record.continuous_collision_status,
        "dynamics_status": record.dynamics_status,
        "draft": "certificates/preflight_record.json",
        "bound_request": "certificates/preflight_request.json",
        "bound_evidence": "certificates/preflight_evidence.json",
        "invalidation_cases": "certificates/invalidation_cases.json",
        "software_cases_total": cases["case_count"],
        "software_cases_passed": sum(item["passed"] for item in cases["cases"]),
        "physical_trials": 0,
        "physical_motion_permitted": False,
        "physical_positive_motion_certificates": 0,
        "ttl_s": 0.25,
        "ttl_scope": "offline preflight contract test, no verified live timing envelope",
        "previous_iface_compatibility": (
            "Frozen IFACE shadow contract remains unchanged. P0 only records an additive "
            "preflight schema with no executable credential or consumer adapter."
        ),
    })
    print(f"certificate preflight BLOCKED; {cases['case_count']} invalidation cases passed")


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("--root", type=Path, required=True)
    run(parser.parse_args().root.resolve())

"""Audit exact named gripper positions for the frozen carton/MoveIt contract.

Standard-library only. Checks sealed bytes, preserves signed values and never
constructs a live RobotState, requests FCL, or dispatches an action.
"""
from argparse import ArgumentParser
import hashlib
import json
import math
from pathlib import Path
import re
import xml.etree.ElementTree as ET


LEFT, RIGHT = "left_finger", "right_finger"
FINGERS = (LEFT, RIGHT)
ARM = tuple(f"Joint{i}" for i in range(1, 7))
ROOT = Path(__file__).resolve().parents[1]
DEFAULT = ROOT / "evidence/mapping_inputs"
PINNED = {
    "frozen_model.xml": "f2dc05fafac156151564496982ebadad54f828720a2fc76e673458cd1a8fae57",
    "frozen_native_core.cpp": "901087402fdd3a9e009357942491468a520044a990c4a843d5fd6d9220b6b730",
    "native_model.urdf": "7812d6b69e854ed9f37b4e3cbd813ecd53dab3504065b2d04d287abc6fd852e0",
    "original_native_rejection.json": "97e319956fa5ecaac490626620a8435447727f5c54adbd0f48cf3bc9372e5595",
    "settle03_restore.json": "2e2e642e1fe5832dbf600dfe07b668fa7eb9405864c11601579802a5fc7c95ac",
    "settle03_snapshot.json": "842f4a92b8be32bf86d3b13a89c1d37fd0b4742e0a0ba429d48b5a97977a090f",
}


def reject(reason):
    raise ValueError(reason)


def parse_parts(value):
    return [float(x) for x in value.split()]


def load_inputs(path=DEFAULT):
    by_name = {}
    for name, expected in PINNED.items():
        content = (Path(path) / name).read_bytes()
        if hashlib.sha256(content).hexdigest() != expected:
            reject("FROZEN_INPUT_HASH_MISMATCH:" + name)
        by_name[name] = content
    return by_name


def contract(inputs):
    model = ET.fromstring(inputs["frozen_model.xml"])
    urdf = ET.fromstring(inputs["native_model.urdf"])
    joints = {}
    dof, qpos = 0, 0
    by_link = {x.attrib["name"]: x for x in model.findall(".//worldbody//body")}
    for body in model.findall(".//worldbody//body"):
        for node in body:
            if node.tag not in ("joint", "freejoint"):
                continue
            kind = "free" if node.tag == "freejoint" else node.get("type", "hinge")
            name = node.attrib["name"]
            if name in joints or kind not in ("free", "slide", "hinge"):
                reject("UNEXPECTED_MODEL_JOINT_LAYOUT")
            joints[name] = {
                "id": len(joints), "qpos_address": qpos, "qvel_address": dof,
                "body": body.attrib["name"], "type": kind, "unit": "m" if kind == "slide" else "rad" if kind == "hinge" else None,
                "joint_range": parse_parts(node.attrib["range"]) if "range" in node.attrib else None,
                "joint_axis_local": parse_parts(node.attrib["axis"]) if "axis" in node.attrib else None,
                "joint_origin_body_m": parse_parts(node.get("pos", "0 0 0")),
            }
            qpos += 7 if kind == "free" else 1
            dof += 6 if kind == "free" else 1
    if tuple(joints) != ARM + FINGERS + ("diagnostic_target_free",) or (qpos, dof) != (15, 14):
        reject("UNEXPECTED_MODEL_JOINT_LAYOUT")

    actuators = {x.attrib["joint"]: (i, x) for i, x in enumerate(model.findall("./actuator/position"))}
    for name in FINGERS:
        info = joints[name]
        actuator, node = actuators[name]
        child = by_link[info["body"]]
        match = urdf.find("./joint[@name='{}']".format(name))
        if node.attrib["ctrllimited"] != "true" or match is None or match.attrib["type"] != "prismatic":
            reject("MODEL_FINGER_IDENTITY_INVALID")
        ulimit = [float(match.find("limit").attrib[x]) for x in ("lower", "upper")]
        uaxis = parse_parts(match.find("axis").attrib["xyz"])
        if (match.find("child").attrib["link"] != info["body"]
                or match.find("parent").attrib["link"] != "Grasp_base"
                or uaxis != info["joint_axis_local"] or ulimit != info["joint_range"]):
            reject("DIFFERENT_FROZEN_JOINT_SEMANTICS")
        info.update(
            actuator_index=actuator, actuator_name=node.attrib["name"],
            control_range_m=parse_parts(node.attrib["ctrlrange"]), urdf_joint_range_m=ulimit,
            mjcf_link_origin_parent_m=parse_parts(child.attrib["pos"]),
            mjcf_link_quaternion_wxyz=parse_parts(child.attrib["quat"]),
            urdf_origin_parent_m=parse_parts(match.find("origin").attrib["xyz"]),
            urdf_origin_parent_rpy_rad=parse_parts(match.find("origin").attrib["rpy"]),
            urdf_mimic=match.find("mimic").attrib if match.find("mimic") is not None else None,
        )
    mimic = joints[LEFT]["urdf_mimic"]
    if (not mimic or mimic["joint"] != RIGHT or float(mimic["multiplier"]) != -1.0
            or float(mimic["offset"]) != 0.0 or joints[RIGHT]["urdf_mimic"] is not None):
        reject("UNEXPECTED_NATIVE_MIMIC")
    native = inputs["frozen_native_core.cpp"].decode("utf-8")
    found = re.findall(
        r'if\(!std::isfinite\(opening\)\|\|opening<0\|\|opening>([.\d]+)\)throw std::runtime_error\("50mm aperture exceeded"\);',
        native,
    )
    if len(found) != 1 or 'state.setVariablePosition("right_finger",opening);' not in native:
        reject("UNEXPECTED_NATIVE_PRECHECK_SOURCE")
    cap = float(found[0])
    if joints[LEFT]["control_range_m"] != [-cap, 0.0] or joints[RIGHT]["control_range_m"] != [0.0, cap]:
        reject("NATIVE_CAP_NOT_EQUAL_TO_ACTUATOR_COMMAND_CAP")
    return {
        "joints": joints, "qpos_length": qpos, "qvel_length": dof,
        "native_right_input_cap_m": cap,
        "nominal_symmetric_opening_cap_m": 2.0 * cap,
        "native_right_input_cap_kind": "frozen C++ request guard, consistent with commanded slider cap, distinct from model joint bounds",
    }


def audit_pair(positions, unit, cfg, *, sample_kind):
    """Audit named SI fields and keep values, even when a physical input is ineligible."""
    if sample_kind not in ("synthetic test", "sealed SETTLE-03 observation"):
        reject("EVIDENCE_CLASS_REQUIRED")
    if unit != "m":
        reject("SIGNED_SLIDER_FIELDS_REQUIRE_METRES")
    if set(positions) != set(FINGERS):
        reject("EXACT_MUJOCO_JOINT_NAMES_REQUIRED")
    raw = {k: positions[k] for k in FINGERS}
    if any(type(v) not in (float, int) or not math.isfinite(v) for v in raw.values()):
        reject("NONFINITE_OR_INVALID_SLIDER")
    limit_rows = {}
    for name, position in raw.items():
        sides = cfg["joints"][name]
        low, high = sides["joint_range"]
        lo_cmd, hi_cmd = sides["control_range_m"]
        limit_rows[name] = dict(
            unchanged_value_m=position,
            within_mjcf_joint_range=low <= position <= high,
            within_urdf_joint_range=sides["urdf_joint_range_m"][0] <= position <= sides["urdf_joint_range_m"][1],
            within_actuator_reference_range=lo_cmd <= position <= hi_cmd,
        )
    mimic_compatible = raw[LEFT] == -raw[RIGHT]
    urdf_ok = all(x["within_urdf_joint_range"] for x in limit_rows.values())
    nominal = raw[RIGHT] - raw[LEFT]
    bilateral_ok = all(x["within_actuator_reference_range"] for x in limit_rows.values())
    native_cap_ok = 0.0 <= raw[RIGHT] <= cfg["native_right_input_cap_m"]
    failures = []
    if not urdf_ok:
        failures.append("MODEL_JOINT_BOUNDS_OR_SIGN")
    if not native_cap_ok:
        failures.append("NATIVE_RIGHT_INPUT_OUTSIDE_LIMIT")
    if not mimic_compatible:
        failures.append("EXACT_DOUBLE_FINGER_UNREPRESENTABLE_BY_NATIVE_MIMIC")
    return {
        "evidence_class": sample_kind,
        "unit": unit,
        "named_signed_positions_unchanged_m": raw,
        "diagnostics": limit_rows,
        "native_right_guard_accepts_scalar": native_cap_ok,
        "both_within_nominal_actuator_reference_range": bilateral_ok,
        "exact_urdf_mimic_compatible": mimic_compatible,
        "signed_sum_q_left_plus_q_right_m": raw[LEFT] + raw[RIGHT],
        "right_input_minus_native_cap_m": raw[RIGHT] - cfg["native_right_input_cap_m"],
        "nominal_joint_travel_difference_m": nominal,
        "nominal_joint_travel_difference_at_most_50mm": nominal <= cfg["nominal_symmetric_opening_cap_m"],
        "joint_travel_difference_is_cad_surface_clearance": False,
        "native_exact_encoding_eligible": not failures,
        "ineligible_reasons": failures,
        "converted_or_clamped": False, "native_queries": 0, "physics_steps": 0,
        "scope": "software representation only—no live RobotState, bounds admission, collision or motion authority",
    }


def audit_real(path=DEFAULT):
    data = load_inputs(path)
    cfg = contract(data)
    snap, restored, original = (json.loads(data[k]) for k in (
        "settle03_snapshot.json", "settle03_restore.json", "original_native_rejection.json"))
    state = snap["state"]
    if (snap["model_sha256"] != PINNED["frozen_model.xml"] or snap["state_spec"] != 8191
            or not snap["passed"] or len(state) != 146 or len(snap["qpos"]) != cfg["qpos_length"]
            or len(snap["qvel"]) != cfg["qvel_length"]
            or snap["source_simulated_seconds"] != state[0]
            or snap["qpos"] != state[1:1+cfg["qpos_length"]]
            or snap["qvel"] != state[1+cfg["qpos_length"]:1+cfg["qpos_length"]+cfg["qvel_length"]]
            or not restored["passed"] or restored["new_physical_steps"] != 0
            or not restored["full_integration_vector_exact_after_import"]
            or not restored["persistent_state_exact_after_forward"]
            or restored["source_time_preserved"] != state[0]
            or restored["snapshot"]["sha256"] != PINNED["settle03_snapshot.json"]
            or original["sources"]["restoration"]["sha256"] != PINNED["settle03_restore.json"]):
        reject("SEALED_RESTORATION_IDENTITY_MISMATCH")
    p = restored["native_projection"]
    raw = {k: snap["qpos"][cfg["joints"][k]["qpos_address"]] for k in FINGERS}
    if (p["left_finger_m"] != raw[LEFT] or p["right_finger_m"] != raw[RIGHT]
            or restored["recomputed"]["robot_qpos"][:8] != snap["qpos"][:8]
            or restored["recomputed"]["robot_qvel"][:8] != snap["qvel"][:8]
            or original["request"]["right_finger_position_m"] != raw[RIGHT]
            or original["original_right_finger_hard_cap_m"] != cfg["native_right_input_cap_m"]
            or original["raw_native_response"]["error"] != "50mm aperture exceeded"
            or original["new_actual_state_fcl_checks"] != 0):
        reject("MEASURED_PAIR_OR_NATIVE_RECEIPT_MISMATCH")
    checked = audit_pair(raw, "m", cfg, sample_kind="sealed SETTLE-03 observation")
    for k in FINGERS:
        binding = cfg["joints"][k]
        idx = binding["actuator_index"]
        checked["diagnostics"][k].update(
            joint_id=binding["id"], qpos_address=binding["qpos_address"], qvel_address=binding["qvel_address"],
            qvel_m_s=snap["qvel"][binding["qvel_address"]],
            control_reference_m=snap["ctrl"][idx],
            restored_force_n=restored["recomputed"]["actuator_force"][idx],
            joint_minus_control_reference_m=raw[k]-snap["ctrl"][idx],
        )
    checked.update(source_time_s=state[0], source_step=snap["source_step"],
                   source_run_id=snap["source_run_id"], restored_cad_aperture_m=p["CAD_aperture_m"],
                   source_sha256=PINNED, frozen_mapping_contract=cfg, original_native_response=original["raw_native_response"])
    return checked


def main():
    a = ArgumentParser(description=__doc__)
    a.add_argument("--inputs", type=Path, default=DEFAULT)
    args = a.parse_args()
    print(json.dumps(audit_real(args.inputs), indent=2, ensure_ascii=False, allow_nan=False))


if __name__ == "__main__":
    main()

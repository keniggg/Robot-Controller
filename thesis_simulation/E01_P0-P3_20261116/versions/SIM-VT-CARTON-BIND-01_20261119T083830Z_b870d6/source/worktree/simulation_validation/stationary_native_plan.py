"""Use source1562 NativeMoveIt to check the fixed carton observation state."""
import argparse
import json
import math
import os
import xml.etree.ElementTree as ET
from pathlib import Path

from simulation_validation.evidence import checked_path, reference, write_new
from simulation_validation.native_moveit import NativeMoveIt


def finite(value, size):
    if len(value) != size or any(type(item) not in (float, int) or not math.isfinite(item) for item in value):
        raise ValueError(f"expected {size} finite numeric values")
    return [float(item) for item in value]


def placement(position, quaternion):
    from tf.transformations import quaternion_matrix

    xyz = finite(position, 3)
    w, x, y, z = finite(quaternion, 4)
    if abs(math.sqrt(w*w + x*x + y*y + z*z) - 1.0) > 1e-8:
        raise ValueError("quaternion must be unit length in MuJoCo wxyz order")
    transform = quaternion_matrix([x, y, z, w])
    transform[:3, 3] = xyz
    return transform


def body_pose(element):
    if any(name in element.attrib for name in ("euler", "axisangle", "xyaxes", "zaxis", "fromto")):
        raise ValueError("unsupported placement representation in frozen model")
    xyz = [float(x) for x in element.get("pos", "0 0 0").split()]
    quat = [float(x) for x in element.get("quat", "1 0 0 0").split()]
    return placement(xyz, quat)


def check_request(model, scene, opening):
    root = ET.parse(model).getroot()
    target = root.find("./worldbody/body[@name='diagnostic_target']")
    support = root.find("./worldbody/body[@name='detected_support']")
    if target is None or support is None:
        raise ValueError("expected carton and support to be top-level physical bodies")
    box = target.find("./geom[@name='target_obb']")
    table = support.find("./geom[@name='detected_support_plane']")
    if box is None or box.get("type") != "box" or table is None or table.get("type") != "plane":
        raise ValueError("expected the bound carton contact box and support plane")
    half_size = finite([float(x) for x in box.get("size", "").split()], 3)
    full_size = [2.0 * x for x in half_size]
    if not all(math.isclose(x, expected, rel_tol=0.0, abs_tol=1e-12)
               for x, expected in zip(full_size, (0.0784, 0.02571, 0.0125))):
        raise ValueError("unexpected carton contact dimensions")
    if not math.isfinite(opening) or not 0.0 < opening <= 0.05:
        raise ValueError("initial opening is outside the source1562 50 mm limit")
    arm = finite(scene["initial_arm_joint_positions_rad"], 6)
    w_from_target = placement(scene["private_object_position_m"], scene["private_object_quaternion_wxyz"])
    scene_objects = [
        {"id": "diagnostic_target", "type": "box", "size": full_size,
         "transform": (w_from_target @ body_pose(box)).reshape(-1).tolist()},
        {"id": "detected_support", "type": "plane", "plane": [0.0, 0.0, 1.0, 0.0],
         "transform": (body_pose(support) @ body_pose(table)).reshape(-1).tolist()},
    ]
    return {"operation": "check", "start": arm, "right_finger_position_m": opening / 2.0,
            "objects": scene_objects}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    for name in ("initial-scene", "model", "build-result", "parameters"):
        parser.add_argument("--" + name, type=Path, required=True)
        parser.add_argument("--" + name + "-sha256", required=True)
    parser.add_argument("--opening-m", type=float, required=True)
    parser.add_argument("--seed", type=int, default=20261119)
    args = parser.parse_args()
    if os.environ.get("INTEGRATED_SANDBOX") != "1":
        raise RuntimeError("kernel isolation required")
    output = Path(os.environ["SIMULATION_VALIDATION_OUTPUT"])
    inputs = {name: {"path": str(getattr(args, name)), "sha256": getattr(args, name + "_sha256")}
              for name in ("initial_scene", "model", "build_result", "parameters")}
    receipt = {"schema": 1, "operation": "native_FCL_static_observation_check",
               "inputs": inputs, "status": "BLOCKED", "mujoco_steps": 0,
               "hardware_connected": False, "motion_authorized": False,
               "world_coordinates": "fixed MuJoCo world = planning scene base_link for frozen A model",
               "scope": "private static MoveIt check; physical model and mapped planning robot need separate collision checks",
               "path_scope": "zero commanded displacement; no OMPL motion generated or dispatched"}
    native = None
    try:
        for item in inputs.values():
            checked_path(item)
        scene = json.loads(args.initial_scene.read_bytes())
        if scene.get("model_sha256", args.model_sha256) != args.model_sha256:
            raise ValueError("initial scene binds a different model")
        request = check_request(args.model, scene, args.opening_m)
        receipt["request"] = request
        receipt["stationary_command_rad"] = {"start": request["start"], "goal": request["start"]}
        native = NativeMoveIt(args.build_result, args.parameters, output / "native", args.seed)
        receipt["native_result"] = native.query(request)
        if receipt["native_result"].get("valid") is not True or receipt["native_result"].get("start_valid") is not True:
            raise ValueError("original FCL stationary state check failed")
        receipt["status"] = "PASS_STATIC_FCL_CHECK"
    except Exception as error:
        receipt["error"] = {"type": type(error).__name__, "message": str(error)}
    finally:
        if native is not None:
            try:
                native.close()
                receipt["native_queries"] = reference(output / "native/queries.jsonl")
            except Exception as error:
                receipt["status"] = "BLOCKED"
                receipt["shutdown_error"] = {"type": type(error).__name__, "message": str(error)}
        write_new(output / "stationary_native_plan.json", receipt)
    return 0 if receipt["status"] == "PASS_STATIC_FCL_CHECK" else 1


if __name__ == "__main__":
    raise SystemExit(main())

#!/usr/bin/env python3
"""Requalify a frozen carton initial state using mj_forward only."""
import argparse
import hashlib
from itertools import product
import json
import os
from pathlib import Path
import sys

import numpy as np

MODEL_PATH = Path("models/SIM_E02_B/carton_proxy")
TRIAL_PATH = Path("datasets/SIM_E02_B/physics_truth/view_contact_01")
JOINTS = [f"Joint{i}" for i in range(1, 7)] + ["left_finger", "right_finger"]
MODEL_ARRAY_PREFIXES = (
    "actuator_", "body_", "cam_", "dof_", "eq_", "exclude_", "geom_",
    "jnt_", "mesh_", "pair_", "skin_",
)
SOURCE_MANIFEST_SHA256 = "8859b41dcc911641fb9397bc671b05d1e63fa0bc6e87018cc846c5f3e8bf7fcf"
LAYOUT = ("nq", "nv", "nu", "na", "nmocap", "nbody", "njnt", "ngeom", "ncam", "nmesh")
ARCHIVE_SHA256 = {
    MODEL_PATH / "model.xml": "e2821dfa90f275170b9acef6eb8cd2cf41e436f9d12b4a1df5171b83af205dc0",
    TRIAL_PATH / "initial_state.npz": "7bd01e196ae70eb59c93b90cb87400136f19ba58f4b306ddf94f92b2bcea5db5",
    TRIAL_PATH / "trial_config.json": "5d38d4fd50f85c58395b3dcd704bb0aab5a9bb2092ff2e6899bcce897575b2c8",
    TRIAL_PATH / "static_preflight.json": "01a9642328086283f474ad274c02cfe549d858e835b3a358dded40ea29e058fd",
}


def digest(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def reference(path):
    resolved = path.resolve(strict=True)
    return {"path": str(resolved), "sha256": digest(resolved)}


def require(condition, explanation):
    if not condition:
        raise ValueError(explanation)


def frozen_sources(root, source_root, manifest_path):
    items = {}
    for name, expected in ARCHIVE_SHA256.items():
        item = reference(root / name)
        require(item["sha256"] == expected, f"Frozen source changed: {name}")
        items[str(name)] = item
    manifest_record = reference(manifest_path)
    require(manifest_record["sha256"] == SOURCE_MANIFEST_SHA256, "Frozen source1562 manifest identity mismatch")
    manifest = json.loads(manifest_path.read_text())
    require(manifest["accepted_archival_source_number"] == 1562, "Expected source1562 manifest")
    canonical = manifest["canonical_source_sha256"]
    for name in ("trajectory_component.py", "virtual_rgbd.py"):
        relative = f"simulation_validation/{name}"
        source = reference(source_root / relative)
        key = next(key for key in canonical if key.endswith("/" + relative))
        require(source["sha256"] == canonical[key], f"Original source identity mismatch: {relative}")
        items[relative] = source
    items["original_execution_source_manifest"] = manifest_record
    return items


def compare_models(frozen, candidate):
    for name in LAYOUT:
        require(getattr(frozen, name) == getattr(candidate, name), f"Layout mismatch: {name}")
    fields = [
        name for name in dir(frozen)
        if name.startswith(MODEL_ARRAY_PREFIXES) and isinstance(getattr(frozen, name), np.ndarray)
        and name != "mesh_pathadr"
    ]
    for name in fields:
        require(np.array_equal(getattr(frozen, name), getattr(candidate, name)),
                f"Frozen model array mismatch: {name}")
    for name in dir(frozen.opt):
        value = getattr(frozen.opt, name)
        if isinstance(value, (np.ndarray, float, int)):
            require(np.array_equal(value, getattr(candidate.opt, name)),
                    f"Frozen physics option mismatch: {name}")
    return fields


def restore_initial(model, data, archive, metadata):
    require(metadata["model_sha256"] == ARCHIVE_SHA256[MODEL_PATH / "model.xml"],
            "Archived initial state's model identity mismatch")
    with np.load(archive, allow_pickle=False) as saved:
        for name in ("qpos", "qvel", "ctrl", "act", "mocap_pos", "mocap_quat", "qacc_warmstart"):
            source = saved[name]
            target = getattr(data, name)
            require(source.shape == target.shape and np.isfinite(source).all(), f"Invalid initial {name}")
            target[:] = source
        data.time = float(saved["time"])
    require(data.time == 0.0 and not np.count_nonzero(data.qvel), "Expected stationary initial state")
    require(np.array_equal(data.qpos, metadata["initial_qpos"])
            and np.array_equal(data.qvel, metadata["initial_qvel"]), "Initial NPZ and trial metadata differ")
    require(model.opt.timestep == 0.002 and metadata["dt_s"] == model.opt.timestep, "Timestep changed")
    ids = np.array([model.joint(name).id for name in JOINTS])
    addresses = model.jnt_qposadr[ids]
    require(np.array_equal(ids, model.actuator_trnid[:8, 0]), "Initial actuator ownership changed")
    q = data.qpos[addresses]
    require(np.array_equal(data.ctrl, q), "Stationary hold command differs from initial robot state")
    limits = model.jnt_range[ids]
    require(np.all(q >= limits[:, 0]) and np.all(q <= limits[:, 1]), "Initial joint limit")
    limits = model.actuator_ctrlrange
    require(np.all(data.ctrl >= limits[:, 0]) and np.all(data.ctrl <= limits[:, 1]), "Initial control limit")
    opening = float(q[-1] - q[-2])
    require(0 < opening <= 0.05 and q[-1] == -q[-2], "Initial finger mimic or 50 mm opening limit")
    target_joint = model.joint("diagnostic_target_free")
    object_start = int(target_joint.qposadr.item())
    obj = data.qpos[object_start:object_start + 7]
    require(abs(float(np.linalg.norm(obj[3:])) - 1.0) <= 1e-8, "Initial object quaternion is not unit")
    require(np.array_equal(obj[:3], metadata["object_initial_xyz_m"])
            and np.array_equal(obj[3:], metadata["object_initial_quat_wxyz"]), "Initial carton pose mismatch")
    require(np.all(np.abs(np.linalg.norm(data.mocap_quat, axis=1) - 1.0) <= 1e-8),
            "Initial support quaternion is not unit")
    return q, obj, opening


def static_geometry(mj, model, data, guard, frozen_init):
    counts_before = data.warning.number.copy()
    mj.mj_forward(model, data)
    require(data.time == 0.0 and np.array_equal(counts_before, data.warning.number),
            "Unexpected time increment or MuJoCo warning during forward")
    require(np.isfinite(data.qacc).all() and np.isfinite(data.qfrc_constraint).all(),
            "Forward dynamics produced non-finite values")
    support = model.body("detected_support").id
    target = model.body("diagnostic_target").id
    target_geom = model.geom("target_obb").id
    support_geom = model.geom("detected_support_plane").id
    require(model.geom_type[target_geom] == mj.mjtGeom.mjGEOM_BOX, "Expected reviewed target collision box")
    require(model.geom_type[support_geom] == mj.mjtGeom.mjGEOM_PLANE, "Expected reviewed support plane")
    require(model.geom_contype[target_geom] > 0 and model.geom_conaffinity[target_geom] > 0,
            "Carton collision geometry inactive")
    require(model.geom_contype[support_geom] > 0 and model.geom_conaffinity[support_geom] > 0,
            "Support collision geometry inactive")
    contacts = []
    for item in data.contact:
        first, second = int(item.geom1), int(item.geom2)
        first_body, second_body = [int(model.geom_bodyid[geom]) for geom in (first, second)]
        contacts.append({
            "body1": model.body(first_body).name or "world",
            "body2": model.body(second_body).name or "world",
            "geom1": first,
            "geom2": second,
            "distance_m": float(item.dist),
            "position_world_m": item.pos.tolist(),
            "target_support": {first_body, second_body} == {target, support},
        })
    failure = guard(contacts)
    require(failure is None, f"Original free-space collision guard returned {failure}: {contacts}")
    support_contacts = [row for row in contacts if row["target_support"]]
    require(support_contacts, "Target support contact absent")
    require(all({row["geom1"], row["geom2"]} == {support_geom, target_geom} for row in support_contacts),
            "Unexpected target/support geometry pair")
    corners = np.asarray(list(product((-1.0, 1.0), repeat=3))) * model.geom_size[target_geom]
    corners = corners @ data.geom_xmat[target_geom].reshape(3, 3).T + data.geom_xpos[target_geom]
    plane_normal = data.geom_xmat[support_geom].reshape(3, 3)[:, 2]
    plane_distances = (corners - data.geom_xpos[support_geom]) @ plane_normal
    require(float(np.min(plane_distances)) == 0.0
            and min(row["distance_m"] for row in support_contacts) == 0.0,
            "Reviewed initial flat carton is not exactly seated on the support")
    camera_id = model.camera("unknown_rgbd").id
    require(model.cam_bodyid[camera_id] == model.body("Link6").id, "Wrist camera owner differs")
    camera = data.camera(camera_id)
    optical = (corners - camera.xpos) @ camera.xmat.reshape(3, 3) @ np.diag([1., -1., -1.])
    require(np.all(optical[:, 2] > 0.0), "Carton footprint intersects optical plane")
    width, height = model.cam_resolution[camera_id]
    fx, fy, cx_offset, cy_offset = model.cam_intrinsic[camera_id]
    sx, sy = [float(v) for v in model.cam_sensorsize[camera_id]]
    focal_px = np.asarray([fx * width / sx, fy * height / sy])
    # Invert source1562 virtual_rgbd.py's principal offsets using pixel-center coordinates.
    principal_px = np.asarray([
        (width - 1) / 2.0 - cx_offset * width / sx,
        (height - 1) / 2.0 + cy_offset * height / sy,
    ])
    points = optical[:, :2] / optical[:, 2:] * focal_px + principal_px
    bounds = np.concatenate([points.min(axis=0), points.max(axis=0)])
    # The prior receipt used a stored pixel K. Compare only after projection from the bound model.
    require(np.allclose(bounds, frozen_init["initial_nominal_box_proj_bounds_xyxy_px"], atol=0.01, rtol=0),
            f"Projected bounds differ from archived initial state: {bounds.tolist()}")
    require(np.all(bounds[:2] >= 0) and np.all(bounds[2:] < [width, height]),
            "Reviewed initial carton footprint leaves frame")
    return {
        "mj_forward_calls": 1,
        "contact_pairs": contacts,
        "unexpected_contact_guard": failure,
        "target_support_contacts": len(support_contacts),
        "support_top_corner_signed_distances_m": plane_distances.tolist(),
        "warning_counts": data.warning.number.tolist(),
        "camera_name": "unknown_rgbd",
        "camera_body": "Link6",
        "camera_world_position_m": camera.xpos.tolist(),
        "camera_world_rotation": camera.xmat.reshape(3, 3).tolist(),
        "camera_resolution_px": [int(width), int(height)],
        "target_collision_box_footprint_xyxy_px": bounds.tolist(),
        "footprint_observation_limits": "Projection of collision box, no RGB-D exposure or detector result",
    }


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--model", type=Path, required=True)
    parser.add_argument("--e02", type=Path, required=True)
    parser.add_argument("--source-root", type=Path, required=True)
    parser.add_argument("--source-manifest", type=Path, required=True)
    parser.add_argument("--mujoco-runtime", type=Path, required=True)
    parser.add_argument("--output", type=Path)
    args = parser.parse_args()
    os.environ["MUJOCO_GL"] = "disable"
    sources = frozen_sources(args.e02, args.source_root, args.source_manifest)
    sys.path[:0] = [str(args.source_root), str(args.mujoco_runtime)]
    import mujoco as mj
    from simulation_validation.trajectory_component import motion_contact_failure

    model_ref = reference(args.model)
    out = {
        "status": "BLOCKED",
        "model": model_ref,
        "sources": sources,
        "candidate_identity": "SIM-E02-B/view_contact_01 archived inputs requalified for static observation",
        "mujoco_version": mj.__version__,
        "mj_step_calls": 0,
        "dynamic_trials": 0,
        "render_calls": 0,
        "motion_authorized": False,
        "native_moveit_run": False,
    }
    try:
        require(mj.__version__ == "3.2.3", "Unexpected MuJoCo version")
        frozen = mj.MjModel.from_xml_path(str(args.e02 / MODEL_PATH / "model.xml"))
        model = mj.MjModel.from_xml_path(str(args.model))
        out["model_fields_equal_to_frozen"] = compare_models(frozen, model)
        data = mj.MjData(model)
        metadata = json.loads((args.e02 / TRIAL_PATH / "trial_config.json").read_text())
        prev = json.loads((args.e02 / TRIAL_PATH / "static_preflight.json").read_text())
        q, obj, opening = restore_initial(model, data, args.e02 / TRIAL_PATH / "initial_state.npz", metadata)
        out["state"] = {
            "time_s": float(data.time),
            "initial_arm_joint_positions_rad": q[:6].tolist(),
            "initial_finger_positions_m": q[6:].tolist(),
            "command_opening_m": opening,
            "private_object_position_m": obj[:3].tolist(),
            "private_object_quaternion_wxyz": obj[3:].tolist(),
            "support_mocap_position_m": data.mocap_pos.tolist(),
            "support_mocap_quaternion_wxyz": data.mocap_quat.tolist(),
            "stationary_control": data.ctrl.tolist(),
            "contact_trajectory_reused": False,
        }
        out["checks"] = static_geometry(mj, model, data, motion_contact_failure, prev)
        out["status"] = "STATIC_INITIAL_STATE_PASS"
    except (ValueError, RuntimeError, KeyError) as error:
        out["failure"] = str(error)
    payload = json.dumps(out, ensure_ascii=False, indent=2, allow_nan=False) + "\n"
    if args.output:
        with args.output.open("x") as stream:
            stream.write(payload)
    else:
        print(payload, end="")
    return 0 if out["status"] == "STATIC_INITIAL_STATE_PASS" else 1


if __name__ == "__main__":
    raise SystemExit(main())

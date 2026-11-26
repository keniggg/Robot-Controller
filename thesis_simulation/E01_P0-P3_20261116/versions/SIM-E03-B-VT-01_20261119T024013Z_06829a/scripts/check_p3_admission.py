#!/usr/bin/env python3
"""Recheck the frozen native adapter's admission and prior view/contact timing, without a physics step."""
import argparse
import hashlib
import json
import os
from pathlib import Path
import subprocess
import sys
from xml.etree import ElementTree as ET


def read_json(path):
    return json.loads(path.read_text(encoding="utf-8"))


def read_rows(path):
    with path.open(encoding="utf-8") as stream:
        return [json.loads(line) for line in stream]


def write_json(path, value):
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(json.dumps(value, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")


def source_ref(path):
    return {"path": str(path), "sha256": hashlib.sha256(path.read_bytes()).hexdigest()}


def native_case(name, command, environment, output, expected):
    process = subprocess.run(command, cwd=output, env=environment, text=True,
                             capture_output=True, timeout=15, check=False)
    result = {"argv": command, "returncode": process.returncode,
              "stdout": process.stdout, "stderr": process.stderr,
              "expected_error": expected, "matched": expected in process.stderr and process.returncode != 0}
    write_json(output / "audit" / (name + ".json"), result)
    if not result["matched"]:
        raise RuntimeError(f"unexpected native response in {name}: {process.stderr}")
    return result["matched"]


def native_plan_reference(command, environment, output, publication, original):
    output_path = publication / "p3_never_created_r27_plan"
    pointer_path = publication / "p3_never_published_r27.json"
    if output_path.exists() or pointer_path.exists():
        raise RuntimeError("refusing an occupied P3 plan or publication path")
    command = command.copy()
    command[command.index("--output") + 1] = str(output_path)
    command[command.index("--publication-root") + 1] = str(publication)
    command[command.index("--publication-pointer") + 1] = str(pointer_path)
    def probe(argv):
        process = subprocess.run(argv, cwd=output, env=environment, text=True,
                                 capture_output=True, timeout=15, check=False)
        return {"argv": argv, "returncode": process.returncode,
                "plan": json.loads(process.stdout) if process.returncode == 0 else None, "stderr": process.stderr,
                "output_created": output_path.exists(), "pointer_created": pointer_path.exists()}

    frozen = probe(command)
    write_json(output / "audit/p3_native_plan_r27_frozen_storage_scope.json", frozen)
    if frozen["output_created"] or frozen["pointer_created"]:
        raise RuntimeError("native reference plan unexpectedly created an output")
    if frozen["returncode"] == 0:
        result = frozen
    else:
        expected = "output must be a new canonical directory on the selected experiment disk"
        if expected not in frozen["stderr"]:
            raise RuntimeError("r27 read-only reference plan failed: " + frozen["stderr"])
        config = read_json(original / ".runtime/experiment_storage.json")
        backend = config["backends"]["ssd"]
        previous = dict(backend)
        backend["experiment_root"] = str(publication)
        for key in ("archive_root", "ros_log_root", "maintenance_root"):
            backend[key] = str(publication / Path(backend[key]).name)
        config_path = output / "configs/p3_audit_storage.json"
        write_json(config_path, config)
        bootstrap = """
import runpy
import sys
from pathlib import Path

tools, config = sys.argv[1:3]
sys.path.insert(0, tools)
import experiment_storage

experiment_storage.CONFIG_PATH = Path(config)
sys.argv = sys.argv[3:]
if len(sys.argv) < 2 or sys.argv[1] != "plan":
    raise RuntimeError("only the read-only native plan is allowed")
runpy.run_module(sys.argv[0], run_name="__main__", alter_sys=True)
"""
        adapted = command[:3] + ["-c", bootstrap, str(original / "tools"), str(config_path)] + command[4:]
        result = probe(adapted)
        result["research_storage_config_changed_keys"] = [name for name in backend if backend[name] != previous[name]]
    write_json(output / "audit/p3_native_plan_r27_reference.json", result)
    if result["returncode"] or result["output_created"] or result["pointer_created"]:
        raise RuntimeError("r27 read-only reference plan failed: " + result["stderr"])
    plan = result["plan"]
    if not plan["operation"] == "plan" or plan["hardware_connected"] or plan["auto_retry"]:
        raise RuntimeError("unexpected native reference plan")
    return {"matched": True, "round_sim_sec": plan["round_sim_sec"], "rounds": plan["rounds"],
            "max_wall_sec": plan["max_wall_sec"], "wall_budget": plan["wall_budget"],
            "physical_progress_watchdog_sec": plan["physical_progress_watchdog_sec"]}


def seconds(a, b):
    return round(a - b, 6)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--versions", required=True, type=Path)
    parser.add_argument("--output", required=True, type=Path)
    parser.add_argument("--native-plan-publication-root", type=Path,
                        help="empty paths within this SSD study directory are validated by the read-only r27 plan")
    args = parser.parse_args()
    reuse = args.versions / "SIM-REUSE-01_20261119T012026Z_3b8ebc"
    e02b = args.versions / "SIM-E02-B_20261118T082354Z_1ba6ab"
    original = (reuse / "source_snapshot/.worktrees/protocol-v3-upgrade").resolve(strict=True)
    root = args.output.resolve()
    root.mkdir(parents=True, exist_ok=True)
    command_path = reuse / "logs/fixed_close_command.json"
    archived = read_json(command_path)
    frozen_command = archived["argv"]
    command = frozen_command.copy()
    command[command.index("run")] = "plan"
    command[command.index("--output") + 1] = str(root / "never_created_native_plan")
    command[command.index("--publication-root") + 1] = str(root)
    command[command.index("--publication-pointer") + 1] = str(root / "never_published.json")
    runtime = original / ".runtime/mujoco-3.2.3"
    environment = dict(archived["environment"], PYTHONPATH=os.pathsep.join(map(str, (original, runtime))),
                       MUJOCO_GL="disable", PYTHONDONTWRITEBYTECODE="1")
    proxy_root = e02b / "models/SIM_E02_B/carton_proxy"
    proxy_model = proxy_root / "model.xml"
    proxy_config = proxy_root / "physics_config.json"
    nominal_model = reuse / "native_runs/fixed_close/physics/scene/model.xml"
    proxy_values = read_json(proxy_config)["model"]
    cart_dims = proxy_values["contact_box"]["full_dimensions_m"]
    primitive_config = {"schema": 1, "kind": "private_opaque_box_world",
                        "dimensions_m": cart_dims, "mass_policy": "preserve_reference_density"}

    long_config = root / "configs" / "p3_guard_probe_carton_dimensions.json"
    legal_config = root / "configs" / "p3_guard_probe_in_range_dimensions.json"
    write_json(long_config, primitive_config)
    write_json(legal_config, dict(primitive_config, dimensions_m=[0.032, cart_dims[1], cart_dims[2]]))
    results = {}
    results["carton_real_001_rejected_by_native_dimensions"] = native_case(
        "p3_native_plan_carton_dimensions", command + ["--world-object", str(long_config)],
        environment, root, "each primitive dimension must be finite and between 5 and 40 mm")
    results["in_range_world_rejected_with_fixed_close_owner"] = native_case(
        "p3_native_plan_ownership", command + ["--world-object", str(legal_config)],
        environment, root, "private object world requires one matching new scene; no historical checkpoint or trajectory owner")
    if (root / "never_created_native_plan").exists() or (root / "never_published.json").exists():
        raise RuntimeError("preflight should not create native output or pointer")
    if args.native_plan_publication_root:
        reference_plan = native_plan_reference(
            command, environment, root, args.native_plan_publication_root.resolve(strict=True), original)
    else:
        reference_plan = {"matched": None, "reason": "no SSD publication root supplied to the script"}

    checkpoint_path = Path(command[command.index("--motion-stage") + 1])
    python_code = """
import hashlib
import json
from pathlib import Path
import sys

import mujoco as mj
from simulation_validation.close_stage_component import CloseStage
from simulation_validation.world_object import derive_xml, validate

nominal, proxy, stage, config = map(Path, sys.argv[1:])
def forbid_step(*args, **kwargs):
    raise RuntimeError("physical step forbidden in this audit")
mj.mj_step = mj.mj_step1 = mj.mj_step2 = forbid_step
models = {}
for name, source in [('r27', nominal), ('carton', proxy)]:
    model = mj.MjModel.from_xml_path(str(source))
    target = mj.mj_name2id(model, mj.mjtObj.mjOBJ_GEOM, 'target_obb')
    camera = mj.mj_name2id(model, mj.mjtObj.mjOBJ_CAMERA, 'unknown_rgbd')
    if min(target, camera) < 0:
        raise RuntimeError('unexpected native identifiers')
    models[name] = {"sha256": hashlib.sha256(source.read_bytes()).hexdigest(),
                    "nq_nv": [model.nq, model.nv],
                    "timestep_s": model.opt.timestep,
                    "target_box_full_dimensions_m": (2 * model.geom_size[target]).tolist(),
                    "target_collision_geom_rgba_alpha": float(model.geom_rgba[target, 3]),
                    "camera_body": mj.mj_id2name(model, mj.mjtObj.mjOBJ_BODY, model.cam_bodyid[camera]),
                    "camera_pos_body_m": model.cam_pos[camera].tolist(),
                    "camera_quat_body_wxyz": model.cam_quat[camera].tolist(),
                    "camera_resolution": model.cam_resolution[camera].tolist(),
                    "camera_intrinsic": model.cam_intrinsic[camera].tolist()}
allowed = json.loads(config.read_text())
validate(allowed)
failures = {}
for name, operation, expected in [
    ('carton_model_not_single_geom_reference', lambda: derive_xml(proxy.read_bytes(), allowed, 1, [1, 1, 1]),
     'one reference box geometry on the target body required'),
    ('carton_cannot_restore_r27_checkpoint', 
     lambda: CloseStage(stage, {'manifest': {'model_sha256': models['carton']['sha256']}}, 8.0),
     'checkpoint model differs from current A physics')]:
    try:
        operation()
    except ValueError as exc:
        if str(exc) != expected:
            raise
        failures[name] = str(exc)
    else:
        raise RuntimeError('expected native rejection for ' + name)
print(json.dumps({"mujoco_version": mj.__version__, "models": models, "guard_rejections": failures}))
"""
    native_import = subprocess.run(
        [archived["argv"][0], "-B", "-s", "-c", python_code,
         str(nominal_model), str(proxy_model), str(checkpoint_path), str(legal_config)],
        env=environment, cwd=root, text=True, capture_output=True, timeout=30, check=False)
    if native_import.returncode:
        raise RuntimeError(native_import.stderr)
    compiled = json.loads(native_import.stdout)
    write_json(root / "audit/p3_native_compile_guard.json", compiled)
    if compiled["models"]["carton"]["sha256"] != proxy_values["model_sha256"]:
        raise RuntimeError("frozen carton physics model does not match configured source")

    visuals = e02b / "results/SIM_E02_B/vision/view_contact_01_frames.jsonl"
    source = e02b / "datasets/SIM_E02_B"
    poses = source / "physics_truth/view_contact_01/steps.jsonl"
    nominal = source / "sensor_observation/nominal/view_contact_01"
    tactile = nominal / "tactile_samples.jsonl"
    camera = nominal / "camera_aligned.jsonl"
    frames = read_rows(visuals)
    physical = read_rows(poses)
    tactile_samples = read_rows(tactile)
    aligned = read_rows(camera)
    detected = [row for row in frames if row["target_prediction_agrees"] is True]
    if not detected:
        raise RuntimeError("view_contact stream expected prior audited target detections")
    first_right = next(row for row in physical if row["right_contact_gt"])
    first_left = next(row for row in physical if row["left_contact_gt"])
    first_both = next(row for row in physical if row["left_contact_gt"] and row["right_contact_gt"])
    first_tactile = next(row for row in tactile_samples if
                         row["attempt_status"] == "delivered" and
                         any(row["tactile_observation"]["valid_mask"]) and
                         max(row["tactile_observation"][f"virtual_tactile_{side}"] for side in ("left", "right")) > 0)
    last_detected = detected[-1]
    first_contact = min(first_right["timestamp_sim"], first_left["timestamp_sim"])
    detected_contact_frames = [row["frame_id"] for row in detected if
        row["left_force_gt_offline_only_N"] > 0 or row["right_force_gt_offline_only_N"] > 0]

    def summarize_aligned(rows):
        first = rows[0]
        return {"rows": len(rows), "first_consumer_timestamp_s": first["timestamp_sim"],
                "first_source_step": first["visual_source_step"],
                "first_release_step": first["visual_delivery_step"],
                "rows_missing_image": sum(row["visual_source_step"] is None for row in rows)}

    delay = source / "sensor_observation/assumed_rgbd_delay/view_contact_01/camera_aligned.jsonl"
    local = source / "sensor_observation/assumed_local_depth_missing/view_contact_01/camera_aligned.jsonl"
    clip_frames_path = e02b / "results/SIM_E02_B/vision/view_clip_01_frames.jsonl"
    clip_frames = read_rows(clip_frames_path)
    phases = {}
    for row in physical:
        time_s = row["timestamp_sim"]
        phase = phases.setdefault(row["phase"], {"start_s": time_s, "end_s": time_s, "records": 0})
        phase["end_s"] = time_s
        phase["records"] += 1
    next_miss = next(row for row in frames if row["step"] > last_detected["step"] and row["prediction_scheduled"])
    contact_frame = next(row for row in frames if row["step"] == first_right["step"])

    def summarize_frame(row):
        values = ("frame_id", "step", "time_s", "visible_px", "fov_coverage", "prediction_scheduled",
                  "detection_status", "frame_geometry_depth_valid_ratio", "occluder_pixels", "prediction_visible_iou")
        return {key: row.get(key) for key in values}

    verified_sources = [
        command_path, nominal_model, proxy_model, proxy_config, checkpoint_path, visuals, poses, tactile, camera,
        delay, local, clip_frames_path, original / "simulation_validation/a_physics_run.py",
        original / "simulation_validation/world_object.py",
        original / "simulation_validation/a_physics_worker.py",
        original / "simulation_validation/close_stage_component.py",
        original / "simulation_validation/trajectory_component.py",
        e02b / "reports/SIM-E02-B_动态YOLO正负例验证.md",
        e02b / "reports/SIM-E02-B_多模态时序数据完整性报告.md"]
    write_json(root / "results/p3_admission.json",
               {"scope": "read-only actual native plan/compile and prior physical group reuse",
                "new_dynamic_trials_started": 0, "new_mj_steps": 0,
                "native_plan_guards": results, "native_r27_reference_plan": reference_plan, "compile_audit": compiled,
                "historical_view_contact_01": {
                    "total_physics_records": len(physical), "all_camera_frames": len(frames),
                    "actual_stages": phases,
                    "regular_camera_frames": sum(row["regular_sample"] for row in frames),
                    "actual_inference_scheduled": sum(row["prediction_scheduled"] for row in frames),
                    "target_agreeing_detections": len(detected),
                    "target_agreeing_detections_with_contact_at_exposure": detected_contact_frames,
                    "first_eligible_source_frame": detected[0]["frame_id"],
                    "last_eligible_source_frame": last_detected["frame_id"],
                    "last_eligible_sample_s": last_detected["time_s"],
                    "first_physical_contact_s": first_contact,
                    "first_right_contact_s": first_right["timestamp_sim"],
                    "first_left_contact_s": first_left["timestamp_sim"],
                    "first_bilateral_contact_s": first_both["timestamp_sim"],
                    "first_nonzero_abstract_touch_source_s": first_tactile["timestamp_sim"],
                    "first_nonzero_abstract_touch_delivery_s": first_tactile["delivery_timestamp_sim"],
                    "age_at_first_contact_s": seconds(first_contact, last_detected["time_s"]),
                    "age_at_first_bilateral_contact_s": seconds(first_both["timestamp_sim"], last_detected["time_s"]),
                    "age_at_first_nonzero_touch_delivery_s": seconds(first_tactile["delivery_timestamp_sim"], last_detected["time_s"]),
                    "last_matching_detection_frame": summarize_frame(last_detected),
                    "next_scheduled_miss_frame": summarize_frame(next_miss),
                    "first_right_contact_frame": summarize_frame(contact_frame),
                    "nominal": summarize_aligned(aligned),
                    "assumed_vision_delay": summarize_aligned(read_rows(delay)),
                    "assumed_local_depth_missing": summarize_aligned(read_rows(local)),
                    "view_failure_reason_counts": {kind: sum(row["target_geometry_state"] == kind for row in frames)
                                                   for kind in sorted({row["target_geometry_state"] for row in frames})}},
                "historical_view_clip_01": {"frames": len(clip_frames),
                    "fov_truncated_frames": sum(r["fov_truncated"] for r in clip_frames),
                    "zero_visible_pixel_frames": sum(r["visible_px"] == 0 for r in clip_frames)},
                "admission": {
                    "V1": "BLOCKED_CURRENT_OVERLAP_NOT_AVAILABLE_AND_NO_COMPATIBLE_GUARDED_CARTON_ROUTE",
                    "V2": "EXISTING_PHYSICAL_VIEW_CONTACT_01_VALID_EARLY_PREDICTION_LOST_BEFORE_CONTACT",
                    "V3": "EXISTING_PHYSICAL_FOV_TRUNCATION_WITH_SAME_SOURCE_HYPOTHETICAL_RGBD_DERIVATIVES",
                    "overall": "DATASET_PARTIAL"},
                "source_references": [source_ref(path) for path in verified_sources]})


if __name__ == "__main__":
    main()

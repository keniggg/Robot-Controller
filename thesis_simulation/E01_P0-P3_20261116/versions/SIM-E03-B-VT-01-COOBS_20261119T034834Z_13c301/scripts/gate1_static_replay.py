"""Render explicitly preselected frozen E02-B contact configurations, with no MuJoCo stepping."""
import argparse
import hashlib
import json
import os
from pathlib import Path
import sys

import numpy as np


def require(condition, reason):
    if not condition:
        raise RuntimeError(reason)


def read(path):
    return json.loads(path.read_text(encoding="utf-8"))


def read_rows(path):
    with path.open(encoding="utf-8") as stream:
        return [json.loads(line) for line in stream if line.strip()]


def write(path, value):
    with path.open("x", encoding="utf-8") as stream:
        json.dump(value, stream, ensure_ascii=False, indent=2, allow_nan=False)
        stream.write("\n")


def sha(path):
    digest = hashlib.sha256()
    with path.open("rb") as stream:
        for block in iter(lambda: stream.read(1 << 20), b""):
            digest.update(block)
    return digest.hexdigest()


def render(e02b, contract_path, output):
    contract = read(contract_path)
    require(contract["max_mj_step_calls"] == 0 and not contract["run_new_episode"], "Static-only contract required")
    static_frames = contract["candidate_frames"]
    require(2 <= len(static_frames) <= 3, "Expected between two and three preselected states")
    require(all(a["frame_id"] + 1 == b["frame_id"] and a["step"] < b["step"] for a, b in zip(static_frames, static_frames[1:])),
            "Candidate states must be consecutive archived images")
    inputs = {}
    manifest = dict(line.split("  ", 1)[::-1] for line in (e02b / "SHA256SUMS").read_text().splitlines())

    def verified(path):
        path = e02b / path
        relative = path.relative_to(e02b).as_posix()
        actual = sha(path)
        require(manifest.get(relative) == actual, "Unbound archived input " + relative)
        inputs[relative] = actual
        return path

    vendor = e02b.parent.parent / "project/vendor"
    os.environ.update(MUJOCO_GL="egl", PYOPENGL_PLATFORM="egl", LIBGL_ALWAYS_SOFTWARE="1", LP_NUM_THREADS="1")
    sys.dont_write_bytecode = True
    sys.path[:0] = [str(vendor / "pyopengl_3_1_7"), str(vendor / "mujoco-3.2.3"), str(e02b / "scripts")]
    verified("scripts/render_scene_b.py")
    verified("scripts/physics_fov_checked.py")
    import cv2
    import mujoco as mj
    import physics_fov_checked as g
    import render_scene_b as source

    attempts = []
    def refuse(*_args, **_kw):
        attempts.append("denied_step_attempt")
        raise RuntimeError("MuJoCo integration prohibited for this replay")
    for name in ("mj_step", "mj_step1", "mj_step2"):
        require(hasattr(mj, name), "Cannot explicitly deny " + name)
        setattr(mj, name, refuse)
    require(mj.__version__ == "3.2.3", "Run with the original frozen MuJoCo build")
    cv2.setNumThreads(1)
    trial = contract["trial"]
    require(trial == "right_02", "This sealed contract covers the original alternate contact family right_02")
    data_root = Path("datasets/SIM_E02_B")
    physical = data_root/"physics_truth"/trial
    model_path = verified(contract["model_path"])
    digest = sha(model_path)
    require(digest == contract["expected_model_sha256"], "Model and contract no longer match")
    physics_cfg = read(verified(model_path.parent.relative_to(e02b) / "physics_config.json"))
    for asset in sorted(model_path.parent.glob("assets/*")):
        verified(asset.relative_to(e02b))
    verified(model_path.parent.relative_to(e02b) / "source_rgb_texture.png")
    summary = read(verified(physical / "summary.json"))
    source_trial = read(verified(physical / "trial_config.json"))
    preflight = read(verified(physical / "static_preflight.json"))
    guards = read(verified("results/SIM_E02_B/p1_guard_revalidation.json"))
    original = read_rows(verified(Path("results/SIM_E02_B/vision") / (trial + "_frames.jsonl")))
    original_meta = read_rows(verified(data_root / "annotations" / trial / "frames.jsonl"))
    appearance = read(verified("configs/p2_formal_appearance.json"))
    require(trial not in appearance["formal_trial_groups"], "Wrong baseline support appearance branch")
    require(summary["failure"] is None and summary["status"] == "complete_guarded_physics"
            and summary["model_xml_sha256"] == source_trial["model_sha256"] == digest
            and guards["model_xml_sha256"] == digest, "The original physical states do not have a matching successful source")
    require(preflight["passed"] and preflight["mj_step_calls"] == 0 and guards["status"] == "PASS",
            "Original physical source preflight did not qualify")
    sampled = read_rows(verified(physical / "sampled_steps.jsonl"))
    dense = read_rows(verified(physical / "steps.jsonl"))
    start_step, end_step = static_frames[0]["step"], static_frames[-1]["step"]
    for k in range(start_step, end_step + 1):
        row = dense[k]
        require(row["step"] == k and row["contact_state_gt"] == "right_only" and not row["unexpected_contacts"],
                "Candidates are not in one historically continuous guarded right-contact segment")
    with np.load(verified(physical / "sample_states.npz"), allow_pickle=False) as z:
        snapshots = {k: z[k] for k in z.files}
    with np.load(verified(physical / "initial_state.npz"), allow_pickle=False) as z:
        initial = {k: z[k] for k in z.files}
    verified(physical / "commands.npz")
    model = mj.MjModel.from_xml_path(str(model_path))
    data = mj.MjData(model)
    source.restore(mj, model, data, initial)
    target = data.body("diagnostic_target")
    origin = target.xpos.copy()
    up = target.xmat.reshape(3, 3)[:, 2].copy()
    first_warnings = [int(w.number) for w in data.warning]
    support_plane = model.geom("detected_support_plane")
    camera = model.camera(source.WRIST)
    scene_parameters = [model.cam_pos.copy(), model.cam_quat.copy(), model.cam_intrinsic.copy(), model.light_pos.copy(),
                        model.light_dir.copy(), model.geom_rgba.copy()]
    candidate_outputs = []
    inspector = g.Contacts(mj, model, physics_cfg["engineering_guards"]["normal_force_positive_n"])
    # Complete all checks before the first output directory is opened.
    for selection in static_frames:
        i = selection["frame_id"]
        archived = sampled[i]
        source.restore(mj, model, data, snapshots, i)
        require(np.array_equal(data.qpos, archived["qpos"]) and np.array_equal(data.qvel, archived["qvel"])
                and np.array_equal(data.ctrl, archived["ctrl"]), "Restored model state disagrees with logged actuator/state vectors")
        require(archived["frame_id"] == i and archived["step"] == selection["step"]
                and abs(data.time - selection["time_s"]) < 1e-9, "Wrong archived clock or frame")
        result = inspector.compute(data)
        failure = g.guard(data, model, physics_cfg, origin, up, result, archived["control_segment"], first_warnings)
        require(failure is None and result["contact_state_gt"] == archived["contact_state_gt"] == "right_only",
                "Static original guard refused candidate %d: %s" % (i, failure or result["contact_state_gt"]))
    output.mkdir(parents=True, exist_ok=False)
    (output/"observations").mkdir()
    (output/"supervision").mkdir()
    capture = source.Capture(mj, model, data, cv2)
    try:
        for selection in static_frames:
            i = selection["frame_id"]
            source.restore(mj, model, data, snapshots, i)
            prior_time = float(data.time)
            rgb, depth, _global, projected, visible, metadata = capture.capture()
            require(prior_time == float(data.time) and not attempts, "Render succeeded only if there was no time advancement")
            prefix = "%06d" % i
            png = output/"observations"/(prefix+".png")
            raw_depth = output/"observations"/(prefix+".npy")
            src_rgb = verified(data_root/"raw_rgb"/trial/(prefix+".png"))
            src_depth = verified(data_root/"raw_depth"/trial/(prefix+".npy"))
            source.write_rgb(png, rgb, cv2)
            np.save(raw_depth, depth, allow_pickle=False)
            rgb_frozen = cv2.imread(str(src_rgb))
            depth_frozen = np.load(src_depth, allow_pickle=False)
            rgb_delta = np.abs(rgb_frozen.astype(np.int16) - cv2.imread(str(png)).astype(np.int16))
            depth_delta = np.abs(depth_frozen.astype(np.float64) - depth.astype(np.float64))
            original_projected = np.load(verified(data_root/"gt_projected_mask"/trial/(prefix+".npy")), allow_pickle=False)
            original_visible = np.load(verified(data_root/"gt_visible_mask"/trial/(prefix+".npy")), allow_pickle=False)
            pose_exact = bool(original_meta[i]["camera_pose"] == metadata["camera_pose"])
            intrinsic_exact = bool(original_meta[i]["camera_intrinsics"] == metadata["camera_intrinsics"])
            require(pose_exact and intrinsic_exact, "Original camera transform or intrinsic mismatch: " + prefix)
            deltas = {"rgb_different_values": int(np.count_nonzero(rgb_delta)),
                      "rgb_difference_max_dn": int(rgb_delta.max()),
                      "rgb_difference_mean_dn": float(rgb_delta.mean()),
                      "depth_different_values": int(np.count_nonzero(depth_delta)),
                      "depth_difference_max_m": float(depth_delta.max()),
                      "projected_mask_difference_pixels": int(np.count_nonzero(projected ^ original_projected)),
                      "visible_mask_difference_pixels": int(np.count_nonzero(visible ^ original_visible))}
            same_rgb = bool(not deltas["rgb_different_values"])
            same_depth = bool(not deltas["depth_different_values"])
            projected_path = output/"supervision"/(prefix+"_projected.npy")
            visible_path = output/"supervision"/(prefix+"_visible.npy")
            np.save(projected_path, projected, allow_pickle=False)
            np.save(visible_path, visible, allow_pickle=False)
            write(output/"supervision"/(prefix+".json"), {
                "frame_id": i, "source_physics_step": selection["step"], "contact_state_offline": "right_only",
                "geometry": metadata, "projected_mask_sha256": sha(projected_path), "visible_mask_sha256": sha(visible_path),
                "reapplied_historical_collision_opening_limit_config": "pass",
            })
            candidate_outputs.append({
                **selection, "trial": trial, "archive_detection_status": original[i]["detection_status"],
                "rgb": png.relative_to(output).as_posix(), "rgb_sha256": sha(png),
                "depth": raw_depth.relative_to(output).as_posix(), "depth_sha256": sha(raw_depth),
                "archived_rgb": src_rgb.relative_to(e02b).as_posix(), "archived_depth": src_depth.relative_to(e02b).as_posix(),
                "exact_rgb_pixels": same_rgb, "exact_depth_values": same_depth,
                "camera_pose_exact": pose_exact, "camera_intrinsics_exact": intrinsic_exact, "archived_raster_deltas": deltas,
            })
    finally:
        capture.close()
    require(not attempts, "An attempt to advance physics invalidates the screen")
    new_parameters = [model.cam_pos, model.cam_quat, model.cam_intrinsic, model.light_pos, model.light_dir, model.geom_rgba]
    require(all(np.array_equal(old, new) for old, new in zip(scene_parameters, new_parameters)), "Scene appearance or installed camera changed")
    write(output/"static_render_receipt.json", {
        "scope": "reconstructed static posed sensor rasters; no dynamic observation or independent episode",
        "trial": trial, "candidate_config_sha256": sha(contract_path), "physical_source_group": summary["physical_condition_id"],
        "original_trajectory_guard_revalidation": "PASS", "applied_physical_state_checks": len(static_frames),
        "archived_contiguous_right_contact_steps": [start_step, end_step], "gaps_in_historical_contact": 0,
        "camera_position_on_Link6_m": camera.pos.tolist(), "camera_quaternion_on_Link6_wxyz": camera.quat.tolist(),
        "support_rgba": support_plane.rgba.tolist(), "mujoco_version": mj.__version__, "actual_mj_step_calls": 0,
        "new_dynamic_trials": 0, "inputs_with_original_hash": inputs, "candidate_observations": candidate_outputs,
    })


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--e02b", type=Path, required=True)
    parser.add_argument("--config", type=Path, required=True)
    parser.add_argument("--output", type=Path, required=True)
    args = parser.parse_args()
    render(args.e02b.resolve(), args.config.resolve(), args.output.resolve())

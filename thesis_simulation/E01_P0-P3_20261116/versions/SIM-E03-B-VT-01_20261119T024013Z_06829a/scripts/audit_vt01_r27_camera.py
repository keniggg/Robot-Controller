"""Evaluate private camera geometry against unchanged historical sensor data."""
import argparse
from collections import Counter
import hashlib
from itertools import product
import json
import os
from pathlib import Path
import sys
import xml.etree.ElementTree as ET

import numpy as np
from PIL import Image

GRIP = "SIM-E04-B-GRIP-01_20261119T015908Z_784150"
REUSE = "SIM-REUSE-01_20261119T012026Z_3b8ebc"
CAMERA = "unknown_rgbd"
OPTICAL_FROM_GL = np.diag([1.0, -1.0, -1.0])


def sha(path):
    h = hashlib.sha256()
    with path.open("rb") as f:
        for chunk in iter(lambda: f.read(1 << 20), b""):
            h.update(chunk)
    return h.hexdigest()


def read(path):
    return json.loads(path.read_text(encoding="utf-8"))


def load_lines(path):
    with path.open(encoding="utf-8") as f:
        return [json.loads(line) for line in f]


def ref(path):
    return {"path": str(path), "sha256": sha(path)}


def write(path, value):
    with path.open("x", encoding="utf-8") as f:
        json.dump(value, f, ensure_ascii=False, indent=2, allow_nan=False)
        f.write("\n")


def base_runtime(worktree):
    os.environ.update(MUJOCO_GL="egl", PYOPENGL_PLATFORM="egl",
                      LIBGL_ALWAYS_SOFTWARE="1", LP_NUM_THREADS="2")
    sys.path[:0] = [str(worktree / ".runtime/mujoco-3.2.3"),
                   str(worktree / "simulation_validation/vendor/pyopengl_3_1_7")]
    import mujoco as mj

    def reject(*args, **kwargs):
        raise RuntimeError("Static camera audit forbids stepping")

    if mj.__version__ != "3.2.3":
        raise ValueError("Original MuJoCo 3.2.3 is required")
    for name in ("mj_step", "mj_step1", "mj_step2", "mj_Euler", "mj_RungeKutta", "mj_implicit"):
        if hasattr(mj, name):
            setattr(mj, name, reject)
    return mj


def calibration(scene, model, camera_index, link6_index):
    root = ET.parse(scene)
    cameras = root.findall(".//body[@name='Link6']/camera[@name='unknown_rgbd']")
    if len(cameras) != 1 or int(model.cam_bodyid[camera_index]) != link6_index:
        raise ValueError("Expected original camera attached to Link6")
    el = cameras[0]
    width, height = map(int, el.get("resolution").split())
    f, p = (list(map(float, el.get(k).split())) for k in ("focal", "principal"))
    if tuple(map(float, el.get("sensorsize").split())) != (1.0, 1.0):
        raise ValueError("Unexpected sensor-size units")
    return {
        "width_px": width, "height_px": height,
        "fx_px": f[0]*width, "fy_px": f[1]*height,
        "cx_px": width/2 - p[0]*width - .5, "cy_px": height/2 + p[1]*height - .5,
        "z_near_m": float(model.vis.map.znear*model.stat.extent),
        "z_far_m": float(model.vis.map.zfar*model.stat.extent),
        "camera_in_Link6_xyz_m": list(map(float, el.get("pos").split())),
        "camera_in_Link6_quaternion_wxyz_GL": list(map(float, el.get("quat").split())),
        "sensor_scope": "ideal matched CAD pinhole; not real hand-eye calibration",
    }


def project_box(cal, center_gl, corners_gl, box_local, cam_to_box, camera_origin_box):
    width, height = cal["width_px"], cal["height_px"]
    fx, fy, cx, cy = (cal[k] for k in ("fx_px", "fy_px", "cx_px", "cy_px"))
    near, far = cal["z_near_m"], cal["z_far_m"]
    x, y, z = (corners_gl @ OPTICAL_FROM_GL).T
    signed = {
        "behind_camera": z, "near": z-near, "far": far-z,
        "left": fx*x+(cx+.5)*z, "right": (width-.5-cx)*z-fx*x,
        "top": fy*y+(cy+.5)*z, "bottom": (height-.5-cy)*z-fy*y,
    }
    separate = [side for side, v in signed.items() if all(v < -1e-12)]
    zc = -float(center_gl[2])
    cen = [fx*center_gl[0]/zc+cx, -fy*center_gl[1]/zc+cy] if zc > 1e-12 else None
    front = z > 1e-12
    bounds = [[float(v.min()), float(v.max())] for v in
              (fx*x[front]/z[front]+cx, fy*y[front]/z[front]+cy)] if any(front) else None
    diagnostic = {
        "exclusive_frustum_planes_all_box_vertices": separate,
        "target_box_center_camera_optical_m": (center_gl @ OPTICAL_FROM_GL).tolist(),
        "target_box_vertex_axial_range_m": [float(z.min()), float(z.max())],
        "target_box_projected_center_px": cen,
        "front_vertex_projection_uv_bounds_px": bounds,
        "minimum_bottom_violation_px_times_depth_m": max(0.0, -float(signed["bottom"].max())),
    }
    if separate:
        return np.zeros((height,width), bool), diagnostic
    u, v = np.meshgrid(np.arange(width), np.arange(height))
    rays = np.stack(((u-cx)/fx, -(v-cy)/fy, -np.ones_like(u)), axis=-1)
    rays = rays @ cam_to_box.T
    low, high = box_local.min(axis=0), box_local.max(axis=0)
    tmin, tmax = np.full(u.shape, near), np.full(u.shape, far)
    miss = np.zeros(u.shape, bool)
    for axis in range(3):
        c = rays[...,axis]
        flat = np.abs(c) < 1e-15
        o = camera_origin_box[axis]
        if not low[axis] <= o <= high[axis]:
            miss |= flat
        divisor = np.where(flat, 1.0, c)
        a, b = (low[axis]-o)/divisor, (high[axis]-o)/divisor
        tmin = np.maximum(tmin, np.where(flat, -np.inf, np.minimum(a,b)))
        tmax = np.minimum(tmax, np.where(flat, np.inf, np.maximum(a,b)))
    return (~miss) & (tmax >= tmin), diagnostic


def geom(mj, model, index):
    return {"geom_id": index, "geom": mj.mj_id2name(model,mj.mjtObj.mjOBJ_GEOM,index),
            "body": mj.mj_id2name(model,mj.mjtObj.mjOBJ_BODY,int(model.geom_bodyid[index]))}


def geom_hist(mj, model, ids, types):
    k, n = np.unique(ids[types == int(mj.mjtObj.mjOBJ_GEOM)], return_counts=True)
    return [{**geom(mj,model,int(i)), "pixels": int(v)} for i,v in zip(k,n)]


def frame_state_index(physics, frames, manifest):
    dt = manifest["timestep_sec"]
    sources = {}
    for frame in frames:
        stamp = frame["simulation_time_sec"]
        step = round(stamp/dt)
        if abs(step*dt-stamp) > 1e-8 or step in sources:
            raise ValueError("Missing exact uniquely timestamped source state")
        sources[step] = frame
    states = {}
    if 0 in sources:
        initial = read(physics / "scene/frames.json")
        if len(initial) != 1 or initial[0]["real_mj_step_calls"] != 0:
            raise ValueError("Expected original initial render state")
        states[0] = initial[0]
    with (physics / "round_00/trajectory.jsonl").open(encoding="utf-8") as f:
        for line in f:
            row = json.loads(line)
            step = row["real_mj_step_calls"]
            if step in sources:
                states[step] = row
    if set(sources) != set(states):
        raise ValueError("Archived state loss")
    return [(idx, sources[idx], states[idx]) for idx in sorted(sources)]


def range_of(rows, key):
    values = [row[key] for row in rows]
    return [min(values), max(values)]


def camera_segment_summary(rows):
    reference = np.asarray(rows[0]["camera_world_xyz_m"])
    first_axis = np.asarray(rows[0]["camera_world_forward"])
    rgb_counts = Counter(row["raw_rgb"]["sha256"] for row in rows)
    geom_totals = Counter()
    for row in rows:
        geom_totals.update({entry["geom"]: entry["pixels"] for entry in row["first_surface_geom_histogram"]})
    phase_counts = Counter(row["source_phase"] for row in rows)
    return {
        "frames": len(rows),
        "model_sha256": rows[0]["model_sha256"],
        "run_id": rows[0]["run_id"],
        "source_times_s": range_of(rows, "source_time_s"),
        "median_exposure_period_s": float(np.median(np.diff([row["source_time_s"] for row in rows]))),
        "unique_raw_rgb_sha256": len(rgb_counts),
        "largest_identical_rgb_group_n": max(rgb_counts.values()),
        "largest_decoded_rgb_delta_from_first_level": max(row["decoded_rgb_linf_from_first_level"] for row in rows),
        "static_rgb_jpeg_byte_exact_frames": sum(row["static_rgb_jpeg_byte_exact"] for row in rows),
        "static_rgb_mae_against_archive_level": range_of(rows, "static_rgb_mae_against_archive_level"),
        "static_depth_array_exact_frames": sum(row["static_depth_array_exact"] for row in rows),
        "static_depth_max_abs_error_m": max(row["static_depth_max_abs_error_m"] for row in rows),
        "all_raw_depth_valid_fraction": range_of(rows, "raw_depth_valid_fraction"),
        "target_in_frustum_frames": sum(row["target_in_frustum"] for row in rows),
        "target_visible_frames": sum(row["target_visible_pixels"] > 0 for row in rows),
        "target_rendered_pixels_total": sum(row["target_visible_pixels"] for row in rows),
        "geom_pixel_totals": dict(geom_totals),
        "target_state_histogram": dict(Counter(row["geometry_state"] for row in rows)),
        "source_phases": dict(phase_counts),
        "max_camera_displacement_from_first_m": max(
            float(np.linalg.norm(np.asarray(row["camera_world_xyz_m"]) - reference))
            for row in rows
        ),
        "max_optical_axis_change_from_first_deg": max(
            float(np.degrees(np.arctan2(
                np.linalg.norm(np.cross(np.asarray(row["camera_world_forward"]), first_axis)),
                np.asarray(row["camera_world_forward"]) @ first_axis,
            ))) for row in rows
        ),
        "target_bottom_vertex_violation_px_times_depth_m": range_of(rows, "minimum_bottom_violation_px_times_depth_m"),
        "raw_depth_center_m": range_of(rows, "raw_depth_center_m"),
        "max_raw_depth_center_support_plane_error_m": max(
            abs(row["raw_depth_center_m"] - row["support_plane_analytic_center_depth_m"])
            for row in rows if row["support_plane_analytic_center_depth_m"] is not None
        ),
    }


def analyze_one(mj, restore_render_state, physics, key):
    import cv2

    manifest = read(physics / "scene/manifest.json")
    scene = physics / "scene/model.xml"
    scene_identity = ref(scene)
    if scene_identity["sha256"] != manifest["model_sha256"]:
        raise ValueError("Archived model XML SHA256 differs from accepted identity")
    frames = load_lines(physics / "rgbd/frames.jsonl")
    if len(frames) != 41:
        raise ValueError("Unexpected original exposure count")
    indexed = frame_state_index(physics, frames, manifest)
    model = mj.MjModel.from_xml_path(str(scene))
    data = mj.MjData(model)
    find_id = lambda kind, name: mj.mj_name2id(model, kind, name)
    camera_index = find_id(mj.mjtObj.mjOBJ_CAMERA, CAMERA)
    link6 = find_id(mj.mjtObj.mjOBJ_BODY, "Link6")
    object_geom = find_id(mj.mjtObj.mjOBJ_GEOM, "target_obb")
    support_geom = find_id(mj.mjtObj.mjOBJ_GEOM, "detected_support_plane")
    if min(camera_index, link6, object_geom, support_geom) < 0:
        raise ValueError("Archived wrist or physical objects could not be bound")
    cal = calibration(scene, model, camera_index, link6)
    width, height = cal["width_px"], cal["height_px"]
    center_u, center_v = width // 2, height // 2
    target_half = model.geom_size[object_geom, :3].copy()
    box = np.array(list(product(*[(-x, x) for x in target_half])))
    support_plane_scope = bool(
        model.geom_type[support_geom] == mj.mjtGeom.mjGEOM_PLANE
    )
    if not support_plane_scope:
        raise ValueError("Expected original planar support")
    first_rgb = None
    result = []
    spec = int(manifest["state_spec"])
    with mj.Renderer(model, height, width) as renderer:
        for step, original, state in indexed:
            t = original["simulation_time_sec"]
            if (abs(state["simulation_time_sec"] - t) > 1e-9
                or original["run_id"] != manifest["run_id"]
                or original["run_id"] != state["run_id"]
                or original["model_sha256"] != scene_identity["sha256"]
                or state["model_sha256"] != original["model_sha256"]
                or original["camera"] != CAMERA
                or original["sequence"] != state["sequence"]
                or original["cycle"] != state["cycle"]):
                raise ValueError(f"Archived camera/state source does not bind at step {step}")
            restore = restore_render_state(mj, model, data, state["state"], spec)
            if data.time != state["simulation_time_sec"]:
                raise ValueError("State and exposure do not use the same archived simulation time")

            camera = data.cam_xpos[camera_index].copy()
            camera_rotation = data.cam_xmat[camera_index].reshape(3, 3).copy()
            target = data.geom_xpos[object_geom].copy()
            target_rotation = data.geom_xmat[object_geom].reshape(3, 3).copy()
            center_gl = (target - camera) @ camera_rotation
            corners_gl = (box @ target_rotation.T + target - camera) @ camera_rotation
            target_inframe, proj = project_box(cal, center_gl, corners_gl, box,
                                               target_rotation.T @ camera_rotation,
                                               (camera - target) @ target_rotation)

            renderer.update_scene(data, camera=CAMERA)
            restored_rgb = renderer.render().copy()
            renderer.enable_segmentation_rendering()
            raster = renderer.render().copy()
            renderer.disable_segmentation_rendering()
            renderer.enable_depth_rendering()
            restored_depth = renderer.render().copy()
            renderer.disable_depth_rendering()
            ids, types = raster[..., 0], raster[..., 1]
            target_visible = (ids == object_geom) & (types == int(mj.mjtObj.mjOBJ_GEOM))
            visible_n = int(target_visible.sum())
            inframe_n = int(target_inframe.sum())
            # Renderer and ray silhouette use different raster conventions near a
            # silhouette edge. A positive segmentation pixel always proves visibility.
            in_frustum = bool(inframe_n or visible_n)
            hidden = target_inframe & ~target_visible
            occluding_geoms = geom_hist(mj, model, ids[hidden], types[hidden])
            if not in_frustum:
                geometry_state = ("outside_frustum" if proj["exclusive_frustum_planes_all_box_vertices"]
                                  else "no_inframe_raster_projection")
            elif visible_n == 0:
                geometry_state = "in_frustum_fully_occluded"
            elif all(target_visible[target_inframe]):
                geometry_state = "visible"
            else:
                geometry_state = "in_frustum_partly_occluded_or_raster_edge_difference"

            index = original["frame_index"]
            rgb_path = physics / "rgbd" / f"{index:06d}.jpg"
            depth_path = physics / "rgbd" / f"{index:06d}.depth.npy"
            raw_jpg = rgb_path.read_bytes()
            raw_rgb = np.asarray(Image.open(rgb_path).convert("RGB")).astype(np.int16)
            old_depth = np.load(depth_path, allow_pickle=False)
            if raw_rgb.shape != (height, width, 3) or old_depth.shape != (height, width):
                raise ValueError("Archived RGB and raw depth do not have expected aligned shape")
            raw_valid = np.isfinite(old_depth) & (old_depth > 0) & (old_depth < 2)
            if abs(float(raw_valid.mean()) - original["depth_valid_fraction"]) > 1e-12:
                raise ValueError("Archived valid pixels differ from frame ledger")
            if first_rgb is None:
                first_rgb = raw_rgb
            ok, encoded = cv2.imencode(".jpg", restored_rgb[..., ::-1], [cv2.IMWRITE_JPEG_QUALITY, 80])
            if not ok:
                raise RuntimeError("Historical JPEG quality reconstruction failed")
            rgb_local = cv2.imdecode(encoded, cv2.IMREAD_COLOR_RGB).astype(np.int16)
            center_cam = np.array([
                (center_u - cal["cx_px"])/cal["fx_px"],
                (center_v - cal["cy_px"])/cal["fy_px"], 1.0,
            ])
            center_ray = camera_rotation @ OPTICAL_FROM_GL @ center_cam
            support_normal = data.geom_xmat[support_geom].reshape(3, 3)[:, 2]
            denominator = center_ray @ support_normal
            center_plane_depth = None
            if abs(denominator) > 1e-12:
                center_plane_depth = (data.geom_xpos[support_geom] - camera) @ support_normal / denominator
            result.append({
                "source_id": key, "source_group_id": "r27_shared_checkpoint_family",
                "frame_id": index, "source_time_s": t, "physics_step": step,
                "time_domain": "mujoco_actual_sim_clock",
                "run_id": original["run_id"], "source_phase": state["phase"],
                "sensor_camera": CAMERA, "model_sha256": scene_identity["sha256"],
                "camera_world_xyz_m": camera.tolist(),
                "camera_world_from_optical_rotation": (camera_rotation @ OPTICAL_FROM_GL).tolist(),
                "camera_world_forward": (-camera_rotation[:, 2]).tolist(),
                "target_world_xyz_m_supervision": target.tolist(),
                "target_in_frustum": in_frustum, "target_projected_in_frustum_pixels": inframe_n,
                "target_visible_pixels": visible_n, "geometry_state": geometry_state,
                "within_frame_visible_share": visible_n/inframe_n if inframe_n else None,
                "candidate_occluding_geom_histogram": occluding_geoms,
                "first_surface_geom_histogram": geom_hist(mj, model, ids, types),
                "target_positive_raw_depth_pixels": int((target_visible & raw_valid).sum()),
                "target_raw_depth_valid_fraction": float(raw_valid[target_visible].mean()) if visible_n else None,
                "raw_rgb": ref(rgb_path), "raw_depth": ref(depth_path),
                "raw_depth_valid_fraction": float(raw_valid.mean()),
                "raw_depth_center_m": float(old_depth[center_v, center_u]),
                "support_plane_analytic_center_depth_m": None if center_plane_depth is None else float(center_plane_depth),
                "decoded_rgb_linf_from_first_level": int(np.max(np.abs(raw_rgb - first_rgb))),
                "static_rgb_mae_against_archive_level": float(np.abs(rgb_local - raw_rgb).mean()),
                "static_rgb_jpeg_byte_exact": encoded.tobytes() == raw_jpg,
                "static_depth_array_exact": bool(np.array_equal(restored_depth, old_depth, equal_nan=True)),
                "static_depth_max_abs_error_m": float(np.nanmax(np.abs(restored_depth - old_depth))),
                "state_replay_integrations": restore["physics_steps"],
                **proj,
            })

    optical = read(physics / "nominal_camera_audit.json")
    projection = read(physics / "camera_projection_check.json")
    intrinsics_summary = {
        "optical_profile": manifest["optical_profile"],
        "target_object_id": "original_r27_diagnostic_target",
        "target_box_full_xyz_m": (2*target_half).tolist(),
        "intrinsics": cal,
        "archived_projection_check_passed": projection["passed"],
        "archived_projection_check_p95_m": projection["p95_error_m"],
        "archived_projection_check_max_m": projection["max_error_m"],
        "archived_nominal_near_optics_accepted": projection.get("nominal_sensor_accepted"),
        "archived_physical_intersection_unresolved_before_nominal_classification": projection["optical_origin_occlusion_unresolved"],
        "archived_acceptable_near_plate_min_m": min(
            row["axial_distance_m"] for row in projection["nominal_optical_model"]["near_intersections"]
        ),
        "archived_acceptable_near_plate_max_m": max(
            row["axial_distance_m"] for row in projection["nominal_optical_model"]["near_intersections"]
        ),
        "archived_unaccepted_near_intersections_n": len(projection["nominal_optical_model"]["rejected_intersections"]),
        "axis_difference_from_recorded_handeye_deg": optical["axis_difference_from_recorded_handeye_deg"],
        "original_cad_assets": [ref(p) for p in sorted((physics / "scene/assets").iterdir()) if p.is_file()],
        "model_xml": scene_identity,
        "scene_manifest": ref(physics / "scene/manifest.json"),
        "source_frame_index": ref(physics / "rgbd/frames.jsonl"),
        "source_initial_state_index": ref(physics / "scene/frames.json"),
        "source_mjstep_trajectory": ref(physics / "round_00/trajectory.jsonl"),
        "nominal_optical_audit": ref(physics / "nominal_camera_audit.json"),
        "source_projection_check": ref(physics / "camera_projection_check.json"),
    }
    return result, intrinsics_summary


def run(versions, output):
    import importlib.util

    worktree = versions / GRIP / "source_snapshot/.worktrees/protocol-v3-upgrade"
    mj = base_runtime(worktree)
    adapters = worktree / "simulation_validation"
    restore_source = adapters / "render_state.py"
    spec = importlib.util.spec_from_file_location("frozen_render_state", restore_source)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)

    cases = [
        (f"GRIP__G{x}", versions / GRIP / "runs" / f"G{x}/physics") for x in range(5)
    ] + [("REUSE__fixed_close", versions / REUSE / "native_runs/fixed_close/physics")]
    sequences = {}
    rows = []
    for key, physics in cases:
        frames, meta = analyze_one(mj, module.restore_render_state, physics, key)
        sequences[key] = {**camera_segment_summary(frames), **meta}
        rows.extend(frames)
        print(key, sequences[key]["frames"], sequences[key]["target_state_histogram"],
              sequences[key]["largest_identical_rgb_group_n"], flush=True)

    source_files = ["render_state.py", "live_telemetry.py", "windows_render_worker.py", "windows_viewer.py"]
    summary = {
        "schema": 1, "evaluation_scope": "offline simulation-derived supervision only",
        "actual_physics_integrations_for_this_audit": 0,
        "restored_archived_real_mujoco_source_frames": len(rows),
        "mujoco_version": mj.__version__,
        "renderer_paths": [ref(adapters / name) for name in source_files],
        "sequences": sequences,
    }
    supervision = output / "datasets/supervision"
    supervision.mkdir(parents=True, exist_ok=True)
    result_dir = output / "results"
    result_dir.mkdir(parents=True, exist_ok=True)
    with (supervision / "r27_wrist_camera_geometry.jsonl").open("x", encoding="utf-8") as f:
        for row in rows:
            f.write(json.dumps(row, ensure_ascii=False, allow_nan=False, separators=(",", ":")) + "\n")
    write(result_dir / "r27_wrist_camera_summary.json", summary)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--versions", type=Path, required=True)
    parser.add_argument("--output", type=Path, required=True)
    opts = parser.parse_args()
    run(opts.versions.resolve(strict=True), opts.output.resolve(strict=True))

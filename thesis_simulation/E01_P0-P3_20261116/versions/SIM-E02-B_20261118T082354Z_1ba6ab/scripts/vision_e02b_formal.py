#!/usr/bin/env python3
"""Re-run frozen perception over the independent SIM-E02-B physical RGB-D captures."""
import argparse
from collections import Counter
import importlib.util
import os
from pathlib import Path
import statistics
import subprocess
import sys

import numpy as np

SCOPE = Path("datasets/SIM_E02_B")
RESULTS = Path("results/SIM_E02_B/vision")
SCREEN = Path("screenshots/SIM_E02_B")
E01 = "SIM-E01-01_20261118T043732Z_87707d"
C01 = "CARTON-01_20261118T012933Z_fba230"
UUID = "32eb02e3-31f1-42c4-9b1a-6af81f5751e3"
DT = .002
REGULAR_INFERENCE_EVERY = 3
MOTION_THRESHOLD_RAD_S = .005
VISUAL_DELAY_STEPS = 30
VISUAL_MAX_AGE_STEPS = 100
FIXED_DEPTH_WINDOW_XYXY = (310, 192, 390, 255)


def check_root(root):
    base = Path("/home/zhuyupei/ssd_data/大论文/E01_P0-P3_20261116/versions")
    if root.parent != base or not root.name.startswith("SIM-E02-B_"):
        raise ValueError("expected new isolated SIM-E02-B SSD version")
    ident = subprocess.check_output(["findmnt", "-n", "-o", "UUID,FSTYPE,OPTIONS", "-T", str(root)],
                                    text=True, cwd=str(root)).strip().split()
    if len(ident) != 3 or ident[:2] != [UUID, "ext4"] or "rw" not in ident[2].split(","):
        raise RuntimeError(f"SSD identity/writability mismatch {ident}")


def source_perception(root):
    original = root.parent / E01 / "scripts/run_perception.py"
    spec = importlib.util.spec_from_file_location("e01_perception_read_only", original)
    module = importlib.util.module_from_spec(spec)
    sys.modules[spec.name] = module
    spec.loader.exec_module(module)
    return module, original


def configure_runtime(root, name):
    runtime = root / "logs/SIM_E02_B" / ("vision_runtime_" + name)
    runtime.mkdir(parents=True, exist_ok=False)
    os.chdir(runtime)
    for variable, subdir in (
        ("YOLO_CONFIG_DIR", "yolo"), ("XDG_CACHE_HOME", "cache"),
        ("MPLCONFIGDIR", "mpl"), ("TORCH_HOME", "torch"),
    ):
        p = runtime / subdir
        p.mkdir()
        os.environ[variable] = str(p)
    os.environ.setdefault("YOLO_OFFLINE", "true")


def load(path):
    import json
    return json.loads(path.read_text(encoding="utf-8"))


def positive_control(root, p, detector):
    c = root.parent / C01
    original = c / "datasets/carton_predictions/simulation_v3_verified/predictions.json"
    outputs = []
    for archived in load(original):
        if archived["sample_id"] not in {
            "B_static_A_texture", "D_uniform_gray_A", "E_recorded_B_texture",
        }:
            continue
        rgb = c / archived["rgb_path"]
        if p.file_sha256(rgb) != archived["input_sha256"]:
            raise ValueError("static benchmark RGB changed")
        prediction, mask = detector.predict(rgb, (489, 653))
        correct = (archived["status"] == "detected") == (mask is not None)
        identical = None
        if mask is not None:
            old_mask = np.load(c / archived["predicted_mask_path"], allow_pickle=False) > 0
            identical = np.array_equal(mask, old_mask)
            correct = correct and identical and abs(prediction["confidence"] - archived["confidence"]) < 1e-6
        if not correct:
            raise ValueError("static frozen detector sentinel disagrees with archive")
        outputs.append({
            "sample_id": archived["sample_id"], "source_rgb": str(rgb), "source_rgb_sha256": p.file_sha256(rgb),
            "archived_status": archived["status"], "replay_status": "detected" if mask is not None else "no_detection",
            "confidence": prediction["confidence"] if prediction else None,
            "mask_pixels": int(mask.sum()) if mask is not None else 0, "mask_exact_replay": identical,
            "same_call_counts": detector.result_counts, "static_only": True,
        })
    if len(outputs) != 3:
        raise ValueError("all three sentinels required")
    return {"archived_static_path": str(original), "archived_static_sha256": p.file_sha256(original), "rows": outputs}


def infer_trial(root, trial, source, p, detector):
    rows = p.read_jsonl(source)
    frames = [p.ObservationFrame.from_row(x) for x in rows]
    if len(frames) == 0:
        raise ValueError(f"empty captured frame sequence {source}")
    if [f.number for f in frames] != list(range(len(frames))):
        raise ValueError("nonregular frame ID provenance changed")
    if any(b.acquisition_s <= a.acquisition_s for a, b in zip(frames, frames[1:])):
        raise ValueError("noncausal physical sample clock")
    pd = root / SCOPE / "yolo_predictions" / trial
    td = root / SCOPE / "tracking" / trial
    pd.mkdir(parents=True)
    td.mkdir(parents=True)
    (pd / "masks").mkdir()
    pred_path, track_path = pd / "predictions.jsonl", td / "observations.jsonl"
    track = p.CausalTracker(trial)
    outputs = []
    tracks = []
    source_hashes = {}
    regular_number = 0
    with pred_path.open("x", encoding="utf-8") as ps, track_path.open("x", encoding="utf-8") as ts:
        for f in frames:
            scheduled = f.regular_sample and regular_number % REGULAR_INFERENCE_EVERY == 0
            if f.regular_sample:
                regular_number += 1
            out, pointers = p.prediction_record(root, pd, detector, f, scheduled)
            for key, path in pointers.items():
                if path.is_file() and path not in source_hashes:
                    source_hashes[path] = p.file_sha256(path)
            if out["detection_status"] == "no_detection" and not pointers["rgb_path"].is_file():
                raise ValueError("missing RGB cannot be counted as evaluated miss")
            tracking = track.update(f, out)
            p.write_jsonl(ps, out)
            p.write_jsonl(ts, tracking)
            outputs.append(out)
            tracks.append(tracking)
    seal = {
        "prediction_before_GT_array_reads": True, "detector": detector.provenance,
        "sources": {str(k.relative_to(root)): v for k, v in source_hashes.items()},
        "frame_index": str(source.relative_to(root)), "frame_index_sha256": p.file_sha256(source),
        "predictor_inputs": ["source_rgb_path"], "regular_schedule_every_n": REGULAR_INFERENCE_EVERY,
        "event_frames_scheduled": False, "predictions": str(pred_path.relative_to(root)),
        "predictions_sha256": p.file_sha256(pred_path), "tracking": str(track_path.relative_to(root)),
        "tracking_sha256": p.file_sha256(track_path),
    }
    p.write_json(pd / "observation_seal.json", seal)
    return rows, outputs, tracks, seal


def record_reason(row, output, rgbd):
    if not rgbd:
        return "rgbd_missing"
    if output["detection_status"] == "inference_error":
        return "inference_error"
    if output["detection_status"] == "not_scheduled":
        return "not_scheduled"
    if output["detection_status"] == "detected":
        return "detected"
    if row["projected_area_px"] == 0:
        if row.get("frustum_depth_clipped", False):
            return "no_projected_pixels_depth_frustum"
        return "no_projected_pixels_geometric"
    if row["visible_area_px"] == 0:
        return "geometric_occlusion_no_visible_pixels"
    return "native_miss_despite_visible_pixels"


def run_lengths(rows, predicate, nominated_only=False):
    best = 0
    run = 0
    for row in rows:
        if nominated_only and not row["prediction_scheduled"]:
            continue
        run = run + 1 if predicate(row) else 0
        best = max(run, best)
    return best


def post_audit(root, dataset_root, source, rows, inputs, tracks, p, trial, archived, seal=None):
    if not (len(rows) == len(inputs) == len(tracks)):
        raise ValueError("nonmatching vision observation lengths")
    if seal is not None:
        if p.file_sha256(p.bound(root, seal["predictions"])) != seal["predictions_sha256"]:
            raise ValueError("frozen observation changed before GT association")
        if p.file_sha256(p.bound(root, seal["tracking"])) != seal["tracking_sha256"]:
            raise ValueError("frozen tracking changed before GT association")
    target = root / RESULTS
    target.mkdir(parents=True, exist_ok=True)
    output = target / (("archived_" if archived else "") + trial + "_frames.jsonl")
    enriched = []
    with output.open("x", encoding="utf-8") as f:
        for row, pred, track in zip(rows, inputs, tracks):
            if row["frame_id"] != pred["frame_id"] or row["frame_id"] != track["frame_id"]:
                raise ValueError("vision frame IDs mismatch")
            if track["timestamp_sim"] != row["timestamp_sim"] or pred["timestamp_sim"] != row["timestamp_sim"]:
                raise ValueError("vision capture time mismatch")
            rgbd = all(p.bound(dataset_root, row[key]).is_file() for key in ("rgb_path", "depth_path", "depth_support_mask"))
            evaluation = {
                "frame_id": row["frame_id"], "step": row.get("physics_step", row.get("step")),
                "time_s": row["timestamp_sim"], "regular_sample": row["regular_sample"],
                "prediction_scheduled": pred["prediction_scheduled"], "detection_status": pred["detection_status"],
                "tracking_status": track["tracking_status"], "track_age_s": track["observation_age"],
                "observation_is_fresh": track["measurement_is_fresh"],
                "track_recovered_after_miss": track["same_track_recovered_after_missed_prediction"],
                "new_track_after_lost": track["new_track_after_lost"],
                "visible_px": row["visible_area_px"], "projected_px": row["projected_area_px"],
                "printed_top_visible_px": row["printed_top_visible_pixels"],
                "target_geometry_state": row["visibility_state"],
                "fov_truncated": row["fov_truncated"], "fov_coverage": row["fov_coverage_ratio"],
                "occluder_pixels": row["occlusion_sources"],
                "native_failure_or_status": record_reason(row, pred, rgbd),
                "rgbd_present": rgbd, "camera_optical_depth_m": row["optical_axis_depth_m"],
                "camera_position_world_m": row["camera_pose"]["position_m"],
                "target_rel_camera_optical_m": (
                    np.asarray(row["camera_pose"]["rotation_to_base_optical"], dtype=float).T
                    @ (np.asarray(row["object_pose_gt"]["position_m"], dtype=float) -
                       np.asarray(row["camera_pose"]["position_m"], dtype=float))
                    ).tolist(),
                "arm_speed_norm_rad_s": float(np.linalg.norm(np.asarray(row["qvel"][:6]))),
                "contact_state_gt_offline_only": row["contact_state_gt"],
                "left_force_gt_offline_only_N": row["left_contact_force_gt"],
                "right_force_gt_offline_only_N": row["right_contact_force_gt"],
                "rgb_path": str(p.bound(dataset_root, row["rgb_path"])),
                "depth_path": str(p.bound(dataset_root, row["depth_path"])),
                "visible_mask_path": str(p.bound(dataset_root, row["gt_visible_mask"])),
                "prediction_mask_path": str(p.bound(dataset_root, pred["predicted_mask"])) if pred["predicted_mask"] else None,
                "predicted_bbox_xywh": pred["predicted_bbox"], "confidence": pred["confidence"],
                "prediction_depth_valid_ratio": (pred.get("depth_quality") or {}).get("valid_depth_ratio"),
                "frame_geometry_depth_valid_ratio": row.get("valid_depth_ratio"),
                "prediction_visible_iou": None, "target_prediction_agrees": False,
            }
            if pred["detection_status"] == "detected":
                mask = np.load(evaluation["prediction_mask_path"], allow_pickle=False).astype(bool)
                gt = np.load(evaluation["visible_mask_path"], allow_pickle=False).astype(bool)
                if mask.shape != gt.shape:
                    raise ValueError("prediction raster differs from frozen ideal view")
                score = np.count_nonzero(mask & gt) / max(1, np.count_nonzero(mask | gt))
                evaluation["prediction_visible_iou"] = score
                evaluation["target_prediction_agrees"] = score >= .5
            p.write_jsonl(f, evaluation)
            enriched.append(evaluation)
    genuine = [r for r in enriched if r["target_prediction_agrees"]]
    dynamic = [r for r in genuine if r["arm_speed_norm_rad_s"] > MOTION_THRESHOLD_RAD_S]
    contact = [r for r in genuine if r["contact_state_gt_offline_only"] != "none"]
    moving_contact = [r for r in contact if r["arm_speed_norm_rad_s"] > MOTION_THRESHOLD_RAD_S]
    clean_frames = [r for r in dynamic if (r["prediction_depth_valid_ratio"] or 0) >= .5]
    max_motion_run = run_lengths(enriched, lambda r: r in clean_frames, nominated_only=True)
    scheduled = [r for r in enriched if r["prediction_scheduled"]]
    assert not any(not r["regular_sample"] for r in scheduled)
    evaluation = {
        "source_frame_index": str(source), "source_frame_index_sha256": p.file_sha256(source),
        "frozen_negative": archived, "trial_id": trial, "rows": str(output.relative_to(root)),
        "frames": len(enriched), "regular_frames": sum(r["regular_sample"] for r in enriched),
        "scheduled_calls": len(scheduled), "status": dict(Counter(r["detection_status"] for r in enriched)),
        "tracker_status": dict(Counter(r["tracking_status"] for r in enriched)),
        "geometry_status": dict(Counter(r["target_geometry_state"] for r in enriched)),
        "reason_or_status": dict(Counter(r["native_failure_or_status"] for r in enriched)),
        "native_miss_with_geometry_visible": sum(r["native_failure_or_status"] == "native_miss_despite_visible_pixels"
                                                for r in enriched),
        "physically_fov_truncated": sum(r["fov_truncated"] for r in enriched),
        "finite_geometry_visible_on_scheduled_calls": sum(r["visible_px"] > 0 for r in scheduled),
        "detected_valid_target": len(genuine),
        "detected_valid_dynamic_target": len(dynamic),
        "detected_valid_target_during_contact": len(contact),
        "detected_valid_moving_target_during_contact": len(moving_contact),
        "has_contacts": any(r["contact_state_gt_offline_only"] != "none" for r in enriched),
        "meaningful_arm_or_finger_occlusion_frames": sum(
            sum(r["occluder_pixels"].get(k, 0) for k in ("arm", "left_finger", "right_finger")) >= .1 * r["projected_px"]
            for r in enriched if r["projected_px"] > 0),
        "consecutive_scheduled_moving_quality_positive_max": max_motion_run,
        "dynamic_positive_gate": max_motion_run >= 3,
        "actual_scheduled_miss_after_track_recovered": sum(bool(r["track_recovered_after_miss"]) for r in enriched),
        "new_tracks_after_lost": sum(bool(r["new_track_after_lost"]) for r in enriched),
        "full_geometry_iou_median_on_valid_target": statistics.median(r["prediction_visible_iou"] for r in genuine)
                                                  if genuine else None,
        "detected_confidence_median_on_valid_target": statistics.median(r["confidence"] for r in genuine) if genuine else None,
        "detected_target_ids": [r["frame_id"] for r in genuine],
        "dynamic_detected_ids": [r["frame_id"] for r in dynamic],
        "coobserved_contact_ids": [r["frame_id"] for r in contact],
        "target_positive_gate_scope": "evaluates overlap with held-out ideal silhouette only after frozen prediction, dynamic requires measured arm velocity norm > .005 rad/s and valid-depth coverage >= .5",
        "absence_of_rgbd_examples": sum(not r["rgbd_present"] for r in enriched),
    }
    p.write_json(target / (("archived_" if archived else "") + trial + "_vision_audit.json"), evaluation)
    return evaluation, enriched


def archive(root, p):
    e = root.parent / E01
    result = []
    for trial in ("nominal_01", "nominal_02"):
        frame_path = e / "datasets/SIM_E01/annotations" / trial / "frames.jsonl"
        frames = p.read_jsonl(frame_path)
        preds = p.read_jsonl(e / "datasets/SIM_E01/yolo_predictions" / trial / "predictions.jsonl")
        tracks = p.read_jsonl(e / "datasets/SIM_E01/tracking" / trial / "observations.jsonl")
        part = post_audit(root, e, frame_path, frames, preds, tracks, p, trial, True)
        result.append(part)
    return result


def assumed_quality(root, trial, rows, p):
    regular = [r for r in rows if r["regular_sample"]]
    dst = root / SCOPE / "assumed_visual_quality" / trial
    dst.mkdir(parents=True)
    depth_out = dst / "synthetic_local_depth_missing"
    depth_out.mkdir()
    revised = []
    fixed_x0, fixed_y0, fixed_x1, fixed_y1 = FIXED_DEPTH_WINDOW_XYXY
    # No GT masks or labels select the artifact window, frame schedule or quality masks.
    for r in regular:
        depth = np.load(r["depth_path"], allow_pickle=False)
        if depth.shape != (489, 653) or depth.dtype.kind != "f":
            raise ValueError("ideal depth reference mismatch")
        depth_copy = depth.copy()
        depth_copy[fixed_y0:fixed_y1, fixed_x0:fixed_x1] = np.nan
        out = depth_out / f"{r['frame_id']:06d}.npy"
        with out.open("xb") as f:
            np.save(f, depth_copy, allow_pickle=False)
        valid_clean = np.isfinite(depth) & (depth >= .03) & (depth <= 2.0)
        valid_fault = np.isfinite(depth_copy) & (depth_copy >= .03) & (depth_copy <= 2.0)
        pred_loss = None
        if r["prediction_mask_path"] is not None:
            observation_mask = np.load(r["prediction_mask_path"], allow_pickle=False)
            pred_loss = int(np.count_nonzero(observation_mask & (valid_clean & ~valid_fault)))
        revised.append({
            "frame_id": r["frame_id"], "timestamp_sim": r["time_s"], "raw_clean_depth": r["depth_path"],
            "source_depth_sha256": p.file_sha256(Path(r["depth_path"])),
            "fault_depth": str(out.relative_to(root)), "fault_depth_sha256": p.file_sha256(out),
            "actual_valid_pixels_removed": int(np.count_nonzero(valid_clean & ~valid_fault)),
            "valid_pixels_removed_in_observed_yolo_mask": pred_loss, "noise_model": "assumed_fixed_rectangle",
        })
    steps = [r["step"] for r in regular]
    if any(not isinstance(s, int) for s in steps):
        raise ValueError("missing physical sample steps")
    latest = None
    cursor = 0
    source_file = dst / "assumed_rgbd_delay.jsonl"
    with source_file.open("x", encoding="utf-8") as f:
        for consumer in regular:
            consuming_step = consumer["step"]
            while cursor < len(regular) and steps[cursor] + VISUAL_DELAY_STEPS <= consuming_step:
                latest = regular[cursor]
                cursor += 1
            age = None if latest is None else (consuming_step - latest["step"]) * DT
            valid = latest is not None and consuming_step - latest["step"] <= VISUAL_MAX_AGE_STEPS
            p.write_jsonl(f, {
                "consumer_frame_id": consumer["frame_id"], "consumer_step": consuming_step,
                "consumer_timestamp_sim": consumer["time_s"], "source_frame_id": latest["frame_id"] if valid else None,
                "source_step": latest["step"] if valid else None,
                "source_timestamp_sim": latest["time_s"] if valid else None,
                "delivery_step": latest["step"] + VISUAL_DELAY_STEPS if valid else None,
                "delivery_timestamp_sim": (latest["step"] + VISUAL_DELAY_STEPS) * DT if valid else None,
                "age_from_source_s": age, "rgbd_available": valid,
                "source_rgb_path": latest["rgb_path"] if valid else None,
                "source_depth_path": latest["depth_path"] if valid else None,
                "condition": "assumed_constant_delay",
            })
    p.write_json(dst / "assumed_local_depth_manifest.json", {
        "trial_id": trial, "noise_model": "assumed_fixed_rectangle",
        "window_xyxy_half_open": FIXED_DEPTH_WINDOW_XYXY, "depth_pixels_inside_window": (fixed_x1 - fixed_x0) *
        (fixed_y1 - fixed_y0), "clean_preserved": True, "seed": None, "rows": revised,
        "trace": "separate ideal depth copy with NaN. No real D405 transfer function",
    })
    delivery = p.read_jsonl(source_file)
    if any(d["source_step"] > d["delivery_step"] or d["delivery_step"] > d["consumer_step"]
           for d in delivery if d["rgbd_available"]):
        raise ValueError("future RGB-D sample delivery in assumed derivative")
    return {
        "parent_trial_id": trial, "condition_resides_in_parent_split": True,
        "local_depth_rows": len(revised), "delay_rows": len(delivery),
        "delay_s": VISUAL_DELAY_STEPS * DT, "missing_rgbd_rows": sum(not r["rgbd_available"] for r in delivery),
        "total_valid_depth_pixels_removed_from_ideal_depth": sum(r["actual_valid_pixels_removed"] for r in revised),
        "masked_target_observation_rows_affected": sum((r["valid_pixels_removed_in_observed_yolo_mask"] or 0) > 0
                                                      for r in revised),
        "source_only": str(dst.relative_to(root)), "physically_observed": False,
    }


def screenshot_bundle(root, p, detector, controls, archived, evaluated):
    cv2 = detector.cv2
    out = root / SCREEN / "vision"
    out.mkdir(parents=True)
    files = []
    static = controls["rows"][0]
    png = cv2.imread(static["source_rgb"])
    if png is None:
        raise ValueError("archived control RGB missing")
    ref = out / "static_A_positive_frozen.png"
    ref.write_bytes(Path(static["source_rgb"]).read_bytes())
    files.append({
        "path": str(ref.relative_to(root)), "sha256": p.file_sha256(ref), "case": "CARTON-01 archived A static",
        "source": static["source_rgb"], "source_sha256": static["source_rgb_sha256"],
    })
    comparisons = []
    if archived:
        old = archived[0][1]
        base = next((r for r in old if r["prediction_scheduled"] and r["visible_px"] > 0), old[0])
        comparisons.append(("archived_negative_geometrically_visible", archived[0][0]["trial_id"], base))
    for stats, rows in evaluated:
        moving_positive = next((r for r in rows if r["target_prediction_agrees"]
                                and r["arm_speed_norm_rad_s"] > MOTION_THRESHOLD_RAD_S), None)
        visible_failure = next((r for r in rows if r["native_failure_or_status"] ==
                               "native_miss_despite_visible_pixels"), None)
        geometrically_occluded = next((r for r in rows if r["target_geometry_state"] in
                                      ("partial_occlusion", "fully_occluded")), None)
        crop_cases = [r for r in rows if r["prediction_scheduled"] and r["fov_truncated"]
                      and r["fov_coverage"] is not None and 0 < r["fov_coverage"] < .8]
        crop = min(crop_cases, key=lambda row:row["fov_coverage"]) if crop_cases else None
        for name, row in (("dynamic_positive", moving_positive), ("visible_native_miss", visible_failure),
                          ("geometry_occlusion", geometrically_occluded), ("fov_crop", crop)):
            if row:
                comparisons.append((name, stats["trial_id"], row))
    for case, trial, r in comparisons:
        rgb = cv2.imread(r["rgb_path"])
        if rgb is None:
            raise ValueError("frame screenshot RGB missing")
        if r["prediction_mask_path"]:
            pm = np.load(r["prediction_mask_path"], allow_pickle=False).astype(bool)
            # Only annotate actual prediction, so a GT silhouette is never rendered as a prediction.
            rgb[pm] = (rgb[pm].astype(float) * .6 + np.array([80, 180, 0]) * .4).astype(np.uint8)
        txt = f"{trial} t={r['time_s']:.3f}s YOLO={r['detection_status']}"
        cv2.rectangle(rgb, (0, 0), (rgb.shape[1] - 1, 34), (21, 21, 21), thickness=-1)
        cv2.putText(rgb, txt, (12, 23), cv2.FONT_HERSHEY_SIMPLEX, .56, (245, 245, 245), 1, cv2.LINE_AA)
        path = out / f"{trial}_{case}.png"
        if not cv2.imwrite(str(path), rgb):
            raise OSError(path)
        files.append({
            "path": str(path.relative_to(root)), "sha256": p.file_sha256(path), "case": case,
            "source": r["rgb_path"], "source_sha256": p.file_sha256(Path(r["rgb_path"])),
            "predicted_mask_path": r["prediction_mask_path"], "prediction_mask_sha256": p.file_sha256(
                Path(r["prediction_mask_path"])) if r["prediction_mask_path"] else None,
            "frame_id": r["frame_id"], "timestamp_sim": r["time_s"], "trial_id": trial,
        })
    p.write_json(out / "vision_screenshot_manifest.json", {"files": files})
    return str((out / "vision_screenshot_manifest.json").relative_to(root))


def write_report(root, controls, archived, evaluated, assumptions, appearance):
    positive = [x[0] for x in evaluated if x[0]["dynamic_positive_gate"]]
    contact_positive = sum(x[0]["detected_valid_target_during_contact"] for x in evaluated)
    state = "PASS" if positive else "HOLD"
    lines = [
        "# SIM-E02-B 动态 YOLO 正负例验证", "",
        f"**G4 {state}。** 独立动态试次通过质量检查的数量为 {len(positive)}。同一视觉时刻有可用 YOLO "
        f"目标预测且触点已建立的帧数为 {contact_positive}。", "",
        "冻结 YOLO 使用原 0: carton 分割权重和生产接收包装，输入全幅 BGR，imgsz 640，conf 0.50，IoU 0.45，"
        "CPU 执行。新动态试次每 3 张规则 15 Hz 视觉帧调用一次。预测与因果跟踪先封存，"
        "评估才读取理想可见掩码和接触记录。", "",
        "## 正例起点和已知差异", "",
        "CARTON-01 真实静态 A 视点有 10/10 接收掩码。冻结 A 纹理静态渲染只在历史证据限定的场景显示同源重投影。"
        "A 顶面中点在光学坐标约 [0.00888, −0.01421, 0.22904] m，四角像素范围 x271–412 / y183–273，"
        "理想顶面 5,130 像素。对应图案长轴在光学坐标为 [+0.8815, +0.4357, −0.1822]。"
        "灰色 A 对照保持等像素覆盖仍漏检，带 A 纹理的 B 视点扩大到 12,006 像素亦漏检。", "",
        "SIM-E01-01 原始 S0 目标中心在同一光学坐标约 [0.00459, 0.08892, 0.13616] m。"
        "目标显著靠近下边界，像素包围框为 x294–377 / y387–489，完整投影的 38.6% 在画幅内。"
        "冻结渲染保留 A 源纹理及同一 653×489 的矫正内参。壳体侧面、背景、照明、透视、像素位置及裁切可共同影响输出。"
        "实际相机拟合与历史手眼独立验证仍缺证据。", "",
        "| CARTON-01 冻结静态控制 | 本次同权重复跑 | 置信度 |",
        "|---|---|---:|",
    ]
    for r in controls["rows"]:
        conf = f'{r["confidence"]:.3f}' if r["confidence"] is not None else "—"
        lines.append(f'| {r["sample_id"]} | {r["replay_status"]} | {conf} |')
    if appearance:
        lines.extend([
            "", "## 动态物理渲染条件", "",
            "A 风格腕部扫视小试保留真实推进的物理状态和原安装转移。源图中 A 纹理方向与静态参考一致。"
            "原支持面为灰色，小试目标的光轴深度约 0.246 m，顶面 4,500–4,600 像素，另显示侧壁。"
            "原材料 19 次冻结推理全部无检出，均有可见目标像素。", "",
            f"在预先选定的同四帧做配对渲染，原材质 0/4，黑色哑光支持面 4/4，"
            f"后者与理想目标可见掩码 IoU {appearance['matte_iou_min']:.3f}–{appearance['matte_iou_max']:.3f}。"
            "选定条件只将支持面的渲染 RGBA 设为 [0,0,0,1]，使其成为不透明黑色。"
            "物体及其纹理、支持几何、碰撞、腕部安装、镜头内参、图像输入流程和阈值保持冻结。"
            "正式条件的适用范围为该模拟材质、对象和相机。靶标背面仍为假设物理代理。", "",
        ])
    lines.extend([
        "", "## 冻结负例与新动态条件", "",
        "| 来源 | 视觉帧／实际调用 | 找到目标／移动时目标有效 | 触点共观测 | 可见但漏检 | 实际画幅裁切 |",
        "|---|---:|---:|---:|---:|---:|",
    ])
    for summary, _ in archived + evaluated:
        marker = "SIM-E01 冻结" if summary["frozen_negative"] else "SIM-E02-B 新增"
        lines.append(f'| {marker} {summary["trial_id"]} | {summary["frames"]}／{summary["scheduled_calls"]} | '
                     f'{summary["detected_valid_target"]}／{summary["detected_valid_dynamic_target"]} | '
                     f'{summary["detected_valid_target_during_contact"]} | '
                     f'{summary["native_miss_with_geometry_visible"]} | {summary["physically_fov_truncated"]} |')
    lines.extend(["", "检测可用条件要求同一移动区间最少三次连续已调度调用有冻结 YOLO 输出、有至少 50% 的预测域有效深度，"
                    "并在离线评价中与理想可见目标掩码 IoU ≥ 0.5。运动由物理推进记录的六轴角速度范数 > 0.005 rad/s 确认。"
                    "该评价只涉及当前模拟目标和视点。", "",
                    "G5 分开记录原 RGB-D 文件缺失、未调度、已执行漏检、推理错误、光学深度或成像平面外无像素、"
                    "几何完全遮挡、几何部分遮挡及画幅裁切。检测与几何状态作为独立字段追溯。", ""])
    for row in assumptions:
        lines.append(f'- {row["parent_trial_id"]} 的假设视觉固定延迟为 {1000 * row["delay_s"]:.0f} ms。'
                     f'写入 {row["delay_rows"]} 条独立交付记录，{row["missing_rgbd_rows"]} 条缺失。'
                     f'固定矩形局部深度缺失影响 {row["masked_target_observation_rows_affected"]} 个观察到预测目标的规则帧。'
                     "采样与质量参数属于理想观测压力测试。")
    names = ("native_miss_with_geometry_visible", "actual_scheduled_miss_after_track_recovered")
    recoveries = sum(x[0][names[1]] for x in evaluated)
    geom = Counter()
    meaningful_occlusions = 0
    for inf, _ in evaluated:
        geom.update(inf["geometry_status"])
        meaningful_occlusions += inf["meaningful_arm_or_finger_occlusion_frames"]
    lines.extend(["", "原始场景中识别到实际遮挡和恢复的记录：", "",
                  f'- 按几何分割计，部分遮挡 {geom["partial_occlusion"]} 帧，完全遮挡 {geom["fully_occluded"]} 帧。',
                  f'- 夹指和机械臂合计遮挡面积达到同帧画内投影 10% 的帧数为 {meaningful_occlusions}。',
                  f'- 已调度漏检后，同一因果 ID 重新获得预测的记录 {recoveries} 次。', ""])
    paired = [data for data, _ in evaluated if data["dynamic_positive_gate"] and data["has_contacts"]]
    if paired:
        lines.append("同一相机扫视、接近和接触物理序列中的动态正例来自 " +
                     "、".join(item["trial_id"] for item in paired) + "。接触时刻的共观测数量单独计入上表。")
    if not contact_positive:
        lines.append("动态观测正例与抓取接触尚无同步共观测证据，视觉—触觉互补收益和公平融合比较继续 HOLD。")
    path = root / "reports/SIM-E02-B_动态YOLO正负例验证.md"
    with path.open("x", encoding="utf-8") as f:
        f.write("\n".join(lines) + "\n")


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--root", type=Path, required=True)
    ap.add_argument("--trial", action="append", default=[])
    ap.add_argument("--sentinel-only", action="store_true")
    opt = ap.parse_args()
    root = opt.root.resolve(strict=True)
    check_root(root)
    configure_runtime(root, "sentinel" if opt.sentinel_only else "all")
    p, frozen_code = source_perception(root)
    detector = p.FrozenDetector(root)
    controls = positive_control(root, p, detector)
    (root / RESULTS).mkdir(parents=True, exist_ok=True)
    if opt.sentinel_only:
        p.write_json(root / RESULTS / "static_frozen_sentinel.json", controls)
        print(f"Static frozen sentinel replayed {len(controls['rows'])} archived samples.")
        return
    archived = archive(root, p)
    evaluated = []
    options = list(dict.fromkeys(opt.trial))
    if not options:
        options = [f.parent.name for f in sorted((root / SCOPE / "annotations").glob("*/frames.jsonl"))]
    for trial in options:
        source = root / SCOPE / "annotations" / trial / "frames.jsonl"
        frames, pred, track, seal = infer_trial(root, trial, source, p, detector)
        evaluated.append(post_audit(root, root, source, frames, pred, track, p, trial, False, seal))
    chosen = next((x for x in evaluated if x[0]["trial_id"] == "view_contact_01" and x[0]["dynamic_positive_gate"]),
                  next((x for x in evaluated if x[0]["dynamic_positive_gate"]), None))
    app_file = root / RESULTS / "pilot_appearance/pilot_appearance_screen.json"
    appearance = {}
    if app_file.is_file():
        io = [entry["gt_iou_evaluation_only"] for entry in load(app_file)["rows"]
              if entry["name"] == "matte_black" and entry["actual_prediction"]]
        if io:
            appearance = {"path": str(app_file.relative_to(root)), "sha256": p.file_sha256(app_file),
                          "matte_iou_min": min(io), "matte_iou_max": max(io),
                          "formal_config": "configs/p2_formal_appearance.json",
                          "formal_config_sha256": p.file_sha256(root/"configs/p2_formal_appearance.json")}
    sensitivity = [assumed_quality(root, chosen[0]["trial_id"], chosen[1], p)] if chosen is not None else []
    screens = screenshot_bundle(root, p, detector, controls, archived, evaluated)
    write_report(root, controls, archived, evaluated, sensitivity, appearance)
    p.write_json(root / RESULTS / "vision_overview.json", {
        "G4": "PASS" if chosen else "HOLD",
        "coobserved_dynamic_contact": sum(x[0]["detected_valid_target_during_contact"] for x in evaluated),
        "coobserved_moving_camera_contact": sum(x[0]["detected_valid_moving_target_during_contact"] for x in evaluated),
        "appearance": appearance,
        "control": controls, "archived_negative": [x[0] for x in archived],
        "new_trials": [x[0] for x in evaluated], "visual_assumptions": sensitivity, "screenshots": screens,
        "implementation_sha256": p.file_sha256(Path(__file__).resolve()),
        "frozen_prior_perception_script": str(frozen_code), "frozen_prior_perception_sha256": p.file_sha256(frozen_code),
        "frozen_detector": detector.provenance,
    })
    print(f"Vision processing completed for {len(evaluated)} new trials. G4 {'PASS' if chosen else 'HOLD'}.")


if __name__ == "__main__":
    main()

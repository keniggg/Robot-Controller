#!/usr/bin/env python3
"""Offline SIM-E01-01 perception and sealed simulation-truth join."""

import argparse
from collections import Counter
from dataclasses import dataclass
from datetime import datetime, timezone
import hashlib
import importlib.util
import json
import math
import os
from pathlib import Path
import re
import subprocess
import time

import numpy as np


WEIGHT_SHA256 = "8aa5ff5112ac9912471323feaba61d3ecc955b91959233d57ba6c41857853ef6"
DETECTOR_SHA256 = "4323749c24eeb044df4ecbd14c379c156fc0c4382c2a392f76ea723ee00df619"
PREDICTOR_PARAMETERS = {
    "conf": 0.50, "iou": 0.45, "imgsz": 640, "device": "cpu",
    "target_class": "carton", "expected_task": "segment", "require_instance_mask": True,
}
SSD_UUID = "32eb02e3-31f1-42c4-9b1a-6af81f5751e3"
MAX_COAST_S = 0.5
MAX_ASSOCIATION_PX = 100.0
PHASES = ("S0", "S1", "S2", "S3", "S4")
OBSERVATION_KEYS = ("rgb_path", "depth_path", "depth_support_mask", "camera_intrinsics")
CONTACT_KEYS = (
    "contact_state_gt", "left_contact_gt", "right_contact_gt", "left_contact_force_gt",
    "right_contact_force_gt", "contact_position_gt", "slip_state_gt", "slip_label_validity",
)


def file_sha256(path):
    digest = hashlib.sha256()
    with path.open("rb") as stream:
        for block in iter(lambda: stream.read(1024 * 1024), b""):
            digest.update(block)
    return digest.hexdigest()


def write_json(path, obj):
    with path.open("x", encoding="utf-8") as handle:
        json.dump(obj, handle, ensure_ascii=False, allow_nan=False, indent=2)
        handle.write("\n")


def write_jsonl(handle, row):
    handle.write(json.dumps(row, ensure_ascii=False, allow_nan=False) + "\n")
    handle.flush()


def read_jsonl(path):
    with path.open(encoding="utf-8") as handle:
        return [json.loads(line) for line in handle if line.strip()]


def bound(root, pointer):
    p = (root / pointer).resolve()
    if root not in p.parents:
        raise ValueError(f"artifact outside version scope: {pointer}")
    return p


def configure_storage(root):
    if not root.name.startswith("SIM-E01-01_") or root.parent.name != "versions":
        raise ValueError("explicit independent SSD version root is required")
    mount = subprocess.run(
        ["findmnt", "-n", "-o", "UUID,OPTIONS", "-T", str(root)],
        check=True, capture_output=True, text=True, cwd=str(root),
    ).stdout.split()
    if len(mount) != 2 or mount[0] != SSD_UUID or "rw" not in mount[1].split(","):
        raise RuntimeError(f"unexpected SSD mount: {mount}")
    logs = root / "logs" / "SIM_E01" / "perception_runtime"
    logs.mkdir(parents=True, exist_ok=True)
    os.chdir(logs)
    for key, name in (
        ("YOLO_CONFIG_DIR", "yolo"), ("XDG_CACHE_HOME", "cache"),
        ("MPLCONFIGDIR", "mpl"), ("TORCH_HOME", "torch"),
    ):
        path = logs / name
        path.mkdir(exist_ok=True)
        os.environ[key] = str(path)


@dataclass(frozen=True)
class ObservationFrame:
    """A restricted source interface for predictor and causal tracker."""

    number: int
    acquisition_s: float
    regular_sample: bool
    sources: dict

    @classmethod
    def from_row(cls, row):
        return cls(
            int(row["frame_id"]), float(row["timestamp_sim"]),
            bool(row.get("regular_sample", True)),
            {name: row[name] for name in OBSERVATION_KEYS},
        )


class FrozenDetector:
    def __init__(self, root):
        base = root.parent.parent
        carton01 = base / "versions" / "CARTON-01_20261118T012933Z_fba230"
        self.checkpoint = base / "source_snapshot" / "active_worktree" / "carton_segment_model" / "best.pt"
        self.wrapper = carton01 / "source_snapshot" / "yolov8_detector.py"
        if file_sha256(self.checkpoint) != WEIGHT_SHA256 or file_sha256(self.wrapper) != DETECTOR_SHA256:
            raise RuntimeError("frozen checkpoint or detector SHA256 mismatch")
        start = time.perf_counter()
        import cv2
        import torch
        import ultralytics

        if torch.__version__ != "2.4.1+cpu" or ultralytics.__version__ != "8.4.80":
            raise RuntimeError("frozen CARTON-01 runtime versions unavailable")
        torch.set_num_threads(2)
        torch.set_num_interop_threads(1)
        cv2.setNumThreads(1)
        self.cv2 = cv2
        spec = importlib.util.spec_from_file_location("sim_e01_frozen_detector", self.wrapper)
        delegate = importlib.util.module_from_spec(spec)
        spec.loader.exec_module(delegate)
        self.delegate = delegate.YOLOv8ObjectDetector(str(self.checkpoint), **PREDICTOR_PARAMETERS)
        if self.delegate.model.task != "segment" or dict(self.delegate.model.names) != {0: "carton"}:
            raise RuntimeError("frozen class map or model task mismatch")
        self.provenance = {
            "weight_path": str(self.checkpoint), "weight_sha256": WEIGHT_SHA256,
            "wrapper_path": str(self.wrapper), "wrapper_sha256": DETECTOR_SHA256,
            "parameters": PREDICTOR_PARAMETERS, "torch_version": torch.__version__,
            "ultralytics_version": ultralytics.__version__, "opencv_version": cv2.__version__,
            "model_load_wall_s": time.perf_counter() - start,
            "input": "saved full raster PNG decoded to original-size uint8 BGR once",
            "class_map": {0: "carton"}, "model_task": "segment",
            "model_role": "frozen semantic predictor, no prefill or training",
            "ultralytics_counts_scope": "after configured conf and NMS, before wrapper selection",
        }
        self.result_counts = None
        original_predict = self.delegate.model.predict

        def inspect_same_call(*args, **kwargs):
            results = original_predict(*args, **kwargs)
            self.result_counts = {
                "boxes_after_threshold_and_nms": sum(len(r.boxes) for r in results if r.boxes is not None),
                "masks_before_wrapper_acceptance": sum(len(r.masks) for r in results if r.masks is not None),
            }
            return results

        self.delegate.model.predict = inspect_same_call

    def predict(self, rgb_path, expected_shape):
        self.result_counts = None
        bgr = self.cv2.imread(str(rgb_path), self.cv2.IMREAD_COLOR)
        if bgr is None or bgr.dtype != np.uint8 or bgr.shape != (*expected_shape, 3):
            raise ValueError("missing PNG or unexpected BGR raster")
        prediction, mask = self.delegate.detect(bgr)
        if prediction is None or mask is None:
            return None, None
        mask = np.asarray(mask) > 0
        if mask.shape != expected_shape or not mask.any():
            raise ValueError("invalid original-raster mask")
        if prediction["label"] != "carton" or prediction["class_id"] != 0:
            raise RuntimeError("unexpected model class")
        return prediction, mask


def center_uv(mask):
    y, x = np.nonzero(mask)
    return [float(x.mean()), float(y.mean())] if len(x) else None


def prediction_depth(depth, support, mask, intrinsics):
    if depth.dtype.kind != "f" or depth.shape != mask.shape:
        raise ValueError("expected matched float depth in metres")
    if support.dtype != np.bool_ or support.shape != depth.shape:
        raise ValueError("expected matched boolean depth support")
    fx, fy, cx, cy = [float(intrinsics[k]) for k in ("fx", "fy", "cx", "cy")]
    if not np.isfinite([fx, fy, cx, cy]).all() or min(fx, fy) <= 0:
        raise ValueError("invalid camera intrinsics")
    region = support & mask
    valid = region & np.isfinite(depth) & (depth >= .03) & (depth <= 2.)
    n_mask, n_support, n_valid = int(mask.sum()), int(region.sum()), int(valid.sum())
    y, x = np.nonzero(valid)
    z = depth[valid].astype(float)
    med = float(np.median(z)) if n_valid else None
    mad = float(np.median(np.abs(z - med))) if n_valid else None
    surface_center = None
    if n_valid:
        points = np.column_stack([(x-cx)*z/fx, (y-cy)*z/fy, z])
        surface_center = points.mean(axis=0).tolist()
    return {
        "mask_pixels": n_mask,
        "support_pixels_in_predicted_mask": n_support,
        "valid_pixels_in_predicted_support": n_valid,
        "support_ratio_in_predicted_mask": n_support / n_mask if n_mask else None,
        "valid_depth_ratio": n_valid / n_support if n_support else None,
        "missing_depth_ratio": 1 - n_valid / n_support if n_support else None,
        "depth_median_m": med, "depth_MAD_m": mad,
        "depth_outlier_ratio_MAD": float(np.mean(np.abs(z-med) > 3 * 1.4826 * mad)) if mad else None,
        "visible_surface_centroid_camera_optical_m": surface_center,
        "scope": "observation only; prediction mask intersect support; metric range 0.03–2 m",
    }


def box_iou(a, b):
    ax, ay, aw, ah = a
    bx, by, bw, bh = b
    dx = max(0, min(ax + aw, bx + bw) - max(ax, bx))
    dy = max(0, min(ay + ah, by + bh) - max(ay, by))
    intersection = dx * dy
    union = aw * ah + bw * bh - intersection
    return intersection / union if union else None


class CausalTracker:
    """Single-class association for observed mask centroids only."""

    def __init__(self, trial):
        self.trial = trial
        self.last = None
        self.sequence = 0
        self.scheduled_loss_since_last = False
        self.previous_status = None
        self.loss_begin = None
        self.previous_frame = -1
        self.previous_time_s = -math.inf

    def update(self, frame, detection):
        n, now, status = frame.number, frame.acquisition_s, detection["detection_status"]
        if n <= self.previous_frame or not math.isfinite(now) or now < self.previous_time_s:
            raise ValueError("noncausal frame order")
        self.previous_frame, self.previous_time_s = n, now
        previous = self.last
        age = now - previous["time"] if previous is not None else None
        row = dict(
            frame_id=n, timestamp_sim=now, detection_status=status, tracking_status="lost",
            track_id=None, tracking_initialized=self.sequence > 0, tracking_confidence=None,
            observation_age=age, last_observed_frame_id=previous["frame"] if previous else None,
            last_observed_timestamp_sim=previous["time"] if previous else None,
            measurement_is_fresh=False, current_center_uv_px=None, current_bbox_xywh_px=None,
            association_displacement_px=None, association_bbox_iou=None, association_depth_delta_m=None,
            same_track_recovered_after_missed_prediction=False, new_track_after_lost=False,
            observation_reason="no_initialized_track" if previous is None else "coast_expired",
        )
        if status == "detected":
            center = detection["mask_centroid_uv_px"]
            bbox = detection["predicted_bbox"]
            depth = detection.get("depth_quality") or {}
            z = depth.get("depth_median_m")
            linked = False
            if previous is not None:
                distance = float(np.linalg.norm(np.array(center) - previous["center"]))
                row["association_displacement_px"] = distance
                row["association_bbox_iou"] = box_iou(previous["bbox"], bbox)
                if z is not None and previous["z"] is not None:
                    row["association_depth_delta_m"] = abs(z - previous["z"])
                linked = age <= MAX_COAST_S and distance <= MAX_ASSOCIATION_PX
            if not linked:
                self.sequence += 1
                row["new_track_after_lost"] = previous is not None and self.previous_status == "lost"
            track_id = f"{self.trial}:track{self.sequence:03d}"
            row.update(
                tracking_status="observed", track_id=track_id, tracking_initialized=True,
                tracking_confidence=detection["confidence"], observation_age=0.,
                last_observed_frame_id=n, last_observed_timestamp_sim=now,
                measurement_is_fresh=True, current_center_uv_px=center, current_bbox_xywh_px=bbox,
                same_track_recovered_after_missed_prediction=linked and self.scheduled_loss_since_last,
                observation_reason="linked" if linked else ("initialized" if previous is None else "new_identity"),
            )
            self.last = dict(time=now, frame=n, center=center, bbox=bbox, z=z, track_id=track_id)
            self.scheduled_loss_since_last = False
        elif previous is not None:
            if status in ("no_detection", "inference_error"):
                self.scheduled_loss_since_last = True
            if age <= MAX_COAST_S:
                row.update(tracking_status="coasting", track_id=previous["track_id"], observation_reason=status)
        if row["tracking_status"] == "lost":
            if self.loss_begin is None:
                self.loss_begin = now
            row["lost_duration_sim_s"] = now - self.loss_begin
        else:
            self.loss_begin = None
            row["lost_duration_sim_s"] = 0.
        row["lost_transition"] = self.previous_status not in (None, "lost") and row["tracking_status"] == "lost"
        self.previous_status = row["tracking_status"]
        return row


def prediction_record(root, output, detector, frame, scheduled):
    sources = frame.sources
    pointers = {k: bound(root, sources[k]) for k in ("rgb_path", "depth_path", "depth_support_mask")}
    row = dict(
        frame_id=frame.number, timestamp_sim=frame.acquisition_s, regular_sample=frame.regular_sample,
        source_rgb_path=sources["rgb_path"], source_depth_path=sources["depth_path"],
        source_support_path=sources["depth_support_mask"], prediction_scheduled=scheduled,
        detection_status="not_scheduled", predicted_mask=None, predicted_mask_sha256=None, predicted_bbox=None,
        confidence=None, mask_area=0, mask_centroid_uv_px=None, prediction_time_wall_s=None,
        prediction_error=None, model_output_counts=None, depth_quality=None, depth_quality_error=None,
    )
    if not scheduled:
        return row, pointers
    begin = time.perf_counter()
    try:
        intrinsics = sources["camera_intrinsics"]
        shape = (int(intrinsics["height"]), int(intrinsics["width"]))
        det, mask = detector.predict(pointers["rgb_path"], shape)
        row["prediction_time_wall_s"] = time.perf_counter() - begin
        row["model_output_counts"] = detector.result_counts
        if mask is None:
            row["detection_status"] = "no_detection"
            return row, pointers
    except Exception as error:
        row.update(detection_status="inference_error", prediction_error=repr(error),
                   prediction_time_wall_s=time.perf_counter() - begin, model_output_counts=detector.result_counts)
        return row, pointers

    mask_path = output / "masks" / f"{frame.number:06d}.npy"
    with mask_path.open("xb") as stream:
        np.save(stream, mask, allow_pickle=False)
    row.update(
        detection_status="detected", predicted_mask=str(mask_path.relative_to(root)),
        predicted_mask_sha256=file_sha256(mask_path), predicted_bbox=list(det["bbox"]),
        confidence=float(det["confidence"]), mask_area=int(mask.sum()), predicted_class="carton",
        mask_centroid_uv_px=center_uv(mask),
    )
    try:
        depth = np.load(pointers["depth_path"], allow_pickle=False)
        support = np.load(pointers["depth_support_mask"], allow_pickle=False)
        row["depth_quality"] = prediction_depth(depth, support, mask, intrinsics)
    except (ValueError, OSError, KeyError) as error:
        row["depth_quality_error"] = repr(error)
    return row, pointers


def infer_trial(root, trial, source_rows, source_index, detector, every):
    start = time.perf_counter()
    dataset = root / "datasets" / "SIM_E01"
    pred_dir, track_dir = (dataset / path / trial for path in ("yolo_predictions", "tracking"))
    for output in (pred_dir, track_dir):
        output.mkdir(parents=True)
    (pred_dir / "masks").mkdir()
    pred_path = pred_dir / "predictions.jsonl"
    track_path = track_dir / "observations.jsonl"
    tracker = CausalTracker(trial)
    predictions, observed = [], []
    source_hashes = {}
    regular_number = 0
    with pred_path.open("x", encoding="utf-8") as p_stream, track_path.open("x", encoding="utf-8") as t_stream:
        for source_row in source_rows:
            frame = ObservationFrame.from_row(source_row)
            scheduled = frame.regular_sample and regular_number % every == 0
            if frame.regular_sample:
                regular_number += 1
            row, pointers = prediction_record(root, pred_dir, detector, frame, scheduled)
            for pointer in pointers.values():
                if pointer not in source_hashes:
                    source_hashes[pointer] = file_sha256(pointer)
            track = tracker.update(frame, row)
            write_jsonl(p_stream, row)
            write_jsonl(t_stream, track)
            predictions.append(row)
            observed.append(track)
    pred_anchor = file_sha256(pred_path)
    track_anchor = file_sha256(track_path)
    stage_a = {
        "scope": "before opening any ground-truth arrays",
        "trial_id": trial,
        "detector": detector.provenance,
        "predictions": str(pred_path.relative_to(root)), "predictions_sha256": pred_anchor,
        "tracking": str(track_path.relative_to(root)), "tracking_sha256": track_anchor,
        "source_index": str(source_index.relative_to(root)), "source_index_sha256": file_sha256(source_index),
        "source_files": {str(p.relative_to(root)): h for p, h in source_hashes.items()},
        "allowed_detector_inputs": ["source_rgb_path"],
        "allowed_tracker_inputs": ["timestamp_sim", "frame_id", "prediction records", "predicted-mask depth quality"],
        "cadence": {"every_n_regular_camera_frames": every, "event_frames_scheduled": False,
                    "source": "counted within trial; pure frame metadata and no GT-dependent schedule"},
        "gate": {"coast_s": MAX_COAST_S, "max_center_displacement_px": MAX_ASSOCIATION_PX,
                 "depth_is_recorded_not_used_to_force_association": True},
        "age_clock": "simulation sample time minus last fresh observation simulation sample time",
        "prediction_wall_s": time.perf_counter() - start,
    }
    write_json(pred_dir / "observation_seal.json", stage_a)
    return predictions, observed, stage_a


def compare_masks(root, truth_pointer, pred):
    empty = {"simulation_mask_IoU": None, "simulation_mask_recall": None,
             "simulation_mask_precision": None, "center_error_px": None}
    if pred["detection_status"] not in ("detected", "no_detection"):
        return dict(empty, evaluation_state="no_scheduled_result")
    truth = np.load(bound(root, truth_pointer), allow_pickle=False)
    if truth.dtype != np.bool_ or truth.ndim != 2:
        raise ValueError("expected two-dimensional boolean simulation visible mask")
    prediction = np.load(bound(root, pred["predicted_mask"]), allow_pickle=False) if pred["predicted_mask"] else np.zeros(truth.shape, bool)
    if prediction.dtype != np.bool_ or prediction.shape != truth.shape:
        raise ValueError("frozen predicted mask does not match simulation truth raster")
    inter = int((truth & prediction).sum())
    union = int((truth | prediction).sum())
    ta, pa = int(truth.sum()), int(prediction.sum())
    truth_center, prediction_center = center_uv(truth), pred["mask_centroid_uv_px"]
    difference = None
    if truth_center is not None and prediction_center is not None:
        difference = float(np.linalg.norm(np.array(truth_center) - prediction_center))
    return dict(
        evaluation_state="available_simulation_only", gt_visible_pixels=ta, predicted_pixels=pa,
        gt_visible_center_uv_px=truth_center, predicted_center_uv_px=prediction_center,
        simulation_mask_IoU=inter / union if union else None,
        simulation_mask_recall=inter / ta if ta else None,
        simulation_mask_precision=inter / pa if pa else None, center_error_px=difference,
        missing_pred_used_for_score_only=pred["predicted_mask"] is None,
    )


def join_record(source, pred, tracking, evaluation, seal, root, trial):
    frame = int(source["frame_id"])
    phase = source.get("simulation_phase", source.get("phase"))
    visibility = {
        key: source.get(key) for key in (
            "projected_area_px", "visible_area_px", "visibility_ratio", "occlusion_ratio",
            "fov_truncated", "fov_coverage", "valid_depth_ratio", "depth_quality",
        )
    }
    contact = {key: source.get(key) for key in CONTACT_KEYS}
    contact["slip_state_gt"] = source.get("slip_state_gt", "unknown")
    contact["slip_label_validity"] = source.get("slip_label_validity", False)
    return {
        "run_id": source.get("run_id", root.name),
        "trial_id": trial, "frame_id": frame, "timestamp_sim": float(source["timestamp_sim"]),
        "timestamp_wall": source["timestamp_wall"], "simulation_phase": phase,
        "physics_step": source.get("step"), "regular_sample": pred["regular_sample"],
        "robot_state": {
            "robot_joint_state": source["robot_joint_state"], "robot_ee_pose": source["robot_ee_pose"],
            "camera_pose": source["camera_pose"], "gripper_opening": source.get("gripper_opening_m"),
            "gripper_command": source["gripper_command"],
        },
        "visual_observation": {
            "rgb_path": source["rgb_path"], "depth_path": source["depth_path"],
            "camera_intrinsics": source["camera_intrinsics"],
            "depth_support_mask": source["depth_support_mask"], "yolo_predicted_mask": pred["predicted_mask"],
            "yolo_detection_status": pred["detection_status"], "predicted_bbox": pred["predicted_bbox"],
            "tracking_status": tracking["tracking_status"], "tracking_confidence": tracking["tracking_confidence"],
            "observation_age": tracking["observation_age"], "track_id": tracking["track_id"],
            "Q_visual": {
                "depth_quality": pred["depth_quality"], "detector_validity": pred["detection_status"],
                "tracking_validity": tracking["tracking_status"], "observation_age": tracking["observation_age"],
                "geometry_observable_without_hidden_inputs": False,
            },
        },
        "simulation_visual_truth": {
            "scope": "offline held-out target ID rendering and object pose only",
            "object_pose_gt": source["object_pose_gt"], "object_velocity_gt": source["object_velocity_gt"],
            "gt_projected_mask": source["gt_projected_mask"], "gt_visible_mask": source["gt_visible_mask"],
            "camera_object_distance": source.get("camera_object_distance_m"),
            "geometric_visibility": visibility, "offline_mask_evaluation": evaluation,
        },
        "simulation_contact_truth": dict(contact, scope="MuJoCo simulated mechanics only"),
        "tactile_observation_placeholder": {"available": False, "source": "not_generated"},
        "prediction_record_source": seal["predictions"], "tracking_record_source": seal["tracking"],
    }


def evaluate_trial(root, trial, source_rows, predictions, observed, seal):
    dataset = root / "datasets" / "SIM_E01"
    results = root / "results" / "SIM_E01" / "detector" / trial
    results.mkdir(parents=True)
    if file_sha256(bound(root, seal["predictions"])) != seal["predictions_sha256"] or file_sha256(bound(root, seal["tracking"])) != seal["tracking_sha256"]:
        raise RuntimeError("changed prediction before opening held-out truth")
    metrics_path = results / "metrics.jsonl"
    combined_path = dataset / "annotations" / trial / "multimodal_frames.jsonl"
    phases = {phase: [] for phase in PHASES}
    predictions_tally = Counter()
    tracking_tally = Counter()
    with metrics_path.open("x", encoding="utf-8") as m_stream, combined_path.open("x", encoding="utf-8") as c_stream:
        for source, pred, track in zip(source_rows, predictions, observed):
            frame = int(source["frame_id"])
            if pred["frame_id"] != frame or track["frame_id"] != frame:
                raise RuntimeError("unmatched prediction or GT frame")
            phase = source.get("simulation_phase", source.get("phase"))
            ev = compare_masks(root, source["gt_visible_mask"], pred)
            metric = dict(ev, run_id=source.get("run_id", root.name), trial_id=trial, frame_id=frame,
                          timestamp_sim=float(source["timestamp_sim"]), phase=phase,
                          detection_status=pred["detection_status"], tracking_status=track["tracking_status"],
                          observation_age=track["observation_age"], confidence=pred["confidence"],
                          predicted_mask=pred["predicted_mask"], predicted_bbox=pred["predicted_bbox"],
                          predicted_mask_pixels=pred["mask_area"], prediction_time_wall_s=pred["prediction_time_wall_s"])
            write_jsonl(m_stream, metric)
            write_jsonl(c_stream, join_record(source, pred, track, ev, seal, root, trial))
            phases.setdefault(phase, []).append(metric)
            predictions_tally[pred["detection_status"]] += 1
            tracking_tally[track["tracking_status"]] += 1
    by_phase = {p: {
        "frames": len(rows),
        "detection_status_counts": dict(Counter(r["detection_status"] for r in rows)),
        "tracking_status_counts": dict(Counter(r["tracking_status"] for r in rows)),
    } for p, rows in phases.items()}
    summary = dict(
        trial_id=trial, total_frames=len(predictions), actual_predictor_calls=sum(r["prediction_scheduled"] for r in predictions),
        inference_errors=predictions_tally["inference_error"], detections=predictions_tally["detected"],
        prediction_status_counts=dict(predictions_tally), tracking_status_counts=dict(tracking_tally),
        by_phase=by_phase, total_inference_wall_s=sum(r["prediction_time_wall_s"] or 0. for r in predictions),
        same_track_recoveries=sum(r["same_track_recovered_after_missed_prediction"] for r in observed),
        lost_transitions=sum(r["lost_transition"] for r in observed),
        longest_sampled_lost_s=max((r["lost_duration_sim_s"] for r in observed), default=None),
        metrics_path=str(metrics_path.relative_to(root)), metrics_sha256=file_sha256(metrics_path),
        combined_path=str(combined_path.relative_to(root)), combined_sha256=file_sha256(combined_path),
        observation_seal=str((dataset / "yolo_predictions" / trial / "observation_seal.json").relative_to(root)),
        full_object_pose_estimated=False, real_D405_dynamic_accuracy=False,
    )
    write_json(results / "summary.json", summary)
    return summary


def run(root, trials, every):
    start = time.perf_counter()
    configure_storage(root)
    detector = FrozenDetector(root)
    output = root / "results" / "SIM_E01" / "detector"
    output.mkdir(parents=True, exist_ok=True)
    dataset = root / "datasets" / "SIM_E01" / "annotations"
    for trial in trials:
        if re.fullmatch(r"[a-zA-Z0-9][a-zA-Z0-9_-]{0,90}", trial) is None:
            raise ValueError("unsafe trial name")
    manifest_path = output / "perception_manifest.json"
    if manifest_path.exists():
        raise FileExistsError(manifest_path)
    summaries = []
    for trial in trials:
        source_index = dataset / trial / "frames.jsonl"
        source = read_jsonl(source_index)
        if not source:
            raise ValueError("no camera frames")
        observations, tracks, seal = infer_trial(root, trial, source, source_index, detector, every)
        summary = evaluate_trial(root, trial, source, observations, tracks, seal)
        summaries.append(summary)
        print(json.dumps(summary, ensure_ascii=False), flush=True)
    write_json(manifest_path, dict(
        schema="sim_e01_01_perception_v1", created_at=datetime.now(timezone.utc).isoformat(),
        script_sha256=file_sha256(Path(__file__).resolve()), trials=summaries, inference=detector.provenance,
        real_hardware_used=False, virtual_tactile_generated=False, fusion_model_training=False,
        dynamic_SDK_degradation_applied=False, wall_seconds=time.perf_counter() - start,
    ))


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--root", type=Path, required=True)
    parser.add_argument("--trial", action="append", required=True)
    parser.add_argument("--every", type=int, default=3)
    args = parser.parse_args()
    if args.every < 1:
        parser.error("--every must be positive")
    run(args.root.resolve(strict=True), list(dict.fromkeys(args.trial)), args.every)

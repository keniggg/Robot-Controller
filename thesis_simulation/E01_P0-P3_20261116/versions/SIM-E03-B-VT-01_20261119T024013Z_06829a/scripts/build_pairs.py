"""Causal, source-grouped pairing of archived camera and tactile clocks."""
from bisect import bisect_right
from collections import Counter
import argparse
import math
from pathlib import Path
import shutil

import numpy as np

from study_vt import Frozen, SRC, csv_rows, dump, jsonl, read, read_rows, require, sha

B = "datasets/SIM_E02_B"
RES = "results/SIM_E02_B"
DT = 0.002
TOL = 1e-8
JOINTS = tuple("Joint" + str(n) for n in range(1, 7)) + ("left_finger", "right_finger")
LABELS = ("no_contact", "left_only_contact", "right_only_contact", "bilateral_contact")


def ordered_clock(items, clock, field="source"):
    steps = [x[clock] for x in items]
    require(all(a < b for a, b in zip(steps, steps[1:])), "Duplicate or reversed " + field)
    return steps


def exact_clock(time_s, step):
    require(math.isfinite(time_s) and abs(time_s - step * DT) < TOL, "Physical step timestamps differ")


def side_name(left, right):
    return LABELS[int(bool(left)) + 2 * int(bool(right))]


def bbox_iou(left, right):
    if left is None or right is None:
        return None
    x, y, w, h = left
    X, Y, W, H = right
    intersection = max(0, min(x+w, X+W)-max(x, X)) * max(0, min(y+h, Y+H)-max(y, Y))
    union = w*h + W*H - intersection
    return intersection / union if union else None


class Inputs:
    def __init__(self, root):
        self.root, self.frozen = root, Frozen()
        self.payloads = {}
        self.depth = {}

    def rows(self, label, relative):
        return list(read_rows(self.frozen.path(label, relative)))

    def data(self, label, relative):
        return read(self.frozen.path(label, relative))

    def archive(self, label, input_path, *, supervision=False):
        if input_path is None:
            return None
        origin = SRC[label] / input_path
        origin = origin.resolve(strict=True)
        require(SRC[label] in origin.parents, "Raw reusable payload outside frozen release: " + str(origin))
        record = self.frozen.confirm(origin)
        target = self.root / "datasets" / ("supervision/assets" if supervision else "raw") / label / origin.relative_to(SRC[label])
        key = str(target.relative_to(self.root))
        if key not in self.payloads:
            target.parent.mkdir(parents=True, exist_ok=True)
            shutil.copyfile(origin, target)
            require(sha(target) == record["sha256"], "Raw SSD study payload copy changed")
            self.payloads[key] = {**record, "copy": key, "bytes": target.stat().st_size,
                                  "partition": "offline_supervision" if supervision else "observation"}
        return key

    def depth_fraction(self, path):
        if path is not None and path not in self.depth:
            d = np.load(self.root / path, allow_pickle=False)
            require(d.ndim == 2 and np.issubdtype(d.dtype, np.floating), "Depth input is not a native floating map")
            valid = np.isfinite(d) & (d > 0)
            self.depth[path] = [float(valid.mean()), list(d.shape)]
        return self.depth.get(path, [None, None])


def build_e02_dense(inputs, trial):
    dense = inputs.rows("E02B", f"{B}/physics_truth/{trial}/steps.jsonl")
    public, private = {}, {}
    for item in dense:
        step, t = item["step"], item["timestamp_sim"]
        exact_clock(t, step)
        require(step == len(public), "Incorrect E02B original dense step sequence")
        joint = item["robot_joint_state"]
        public[step] = {"step": step, "time_s": t, "joint_position": [joint[k] for k in JOINTS],
                        "joint_velocity": item["qvel"][:8], "written_reference": item["ctrl"][:8],
                        "actual_opening_m": item["gripper_opening_m"],
                        "end_effector_pose": {k: item["robot_ee_pose"][k] for k in ("position_m", "quaternion_wxyz", "frame")}}
        private[step] = {"step": step, "time_s": t, "contact_label": side_name(item["left_contact_gt"], item["right_contact_gt"]),
                         "label_valid": True, "left_force_n": item["left_contact_force_gt"],
                         "right_force_n": item["right_contact_force_gt"], "stage": item["phase"],
                         "source_contact_cutoff_n": item["contact_threshold_n"]}
    return dense, public, private


def e02_visual(inputs, trial, condition, dense):
    rows = inputs.rows("E02B", f"{B}/sensor_observation/{condition}/{trial}/camera_aligned.jsonl")
    preds = {r["frame_id"]: r for r in inputs.rows("E02B", f"{B}/yolo_predictions/{trial}/predictions.jsonl")}
    native = {r["physics_step"]: r for r in inputs.rows("E02B", f"{B}/sensor_observation/nominal/{trial}/camera_aligned.jsonl")}
    geometry = inputs.rows("E02B", f"{RES}/vision/{trial}_frames.jsonl")
    gt = []
    if condition == "nominal":
        for row in geometry:
            step = row["step"]
            item = {
                "frame_id": row["frame_id"], "source_step": step, "source_time_s": row["time_s"],
                "regular_sample": row["regular_sample"], "geometry_status": row["target_geometry_state"],
                "visible_px": row["visible_px"], "projected_inframe_px": row["projected_px"],
                "in_frame_fraction": row["fov_coverage"], "fov_truncated": row["fov_truncated"],
                "occluder_pixels": row["occluder_pixels"], "prediction_match_iou": row.get("prediction_visible_iou"),
                "prediction_target_agrees": row.get("target_prediction_agrees"),
                "target_depth_valid_ratio": row.get("frame_geometry_depth_valid_ratio"),
                "object_pose": dense[step]["object_pose_gt"], "camera_to_target_optical_m": row["target_rel_camera_optical_m"],
                "visible_mask": inputs.archive("E02B", row.get("visible_mask_path"), supervision=True),
            }
            gt.append(item)
    result, last_bbox, seen = [], None, set()
    for packet in rows:
        source_step = packet["visual_source_step"]
        delivered = packet["visual_delivery_step"]
        if source_step is None or source_step in seen:
            continue
        require(source_step <= delivered <= packet["physics_step"], "E02B delivery ledger is noncausal")
        seen.add(source_step)
        original = native[source_step]
        frame_id = original["frame_id"]
        observation = packet["sensor_observation"]["visual_observation"]
        pred = preds[frame_id]
        valid = observation["yolo_status"] == "detected" and observation["yolo_mask"] is not None
        current_bbox = pred["predicted_bbox"] if valid else None
        rgb = inputs.archive("E02B", observation["rgb"])
        depth = inputs.archive("E02B", observation["depth"])
        valid_fraction, shape = inputs.depth_fraction(depth)
        scope = "archived_assumed_60ms_schedule" if condition == "assumed_rgbd_delay" else "archived_nominal_offline_release_schedule"
        result.append({
            "frame_id": frame_id, "source_step": source_step, "source_time_s": dense[source_step]["timestamp_sim"],
            "delivery_step": delivered, "delivery_time_s": dense[delivered]["timestamp_sim"],
            "delivery_scope": scope, "real_online_inference_delivery_time_s": None,
            "native_camera": dense[source_step]["camera_id"], "regular_sample": original["regular_sample"],
            "camera_pose": dense[source_step]["camera_pose"], "camera_intrinsics": observation["camera_intrinsics"],
            "rgb": rgb, "depth": depth, "support_mask": inputs.archive("E02B", observation["support"]),
            "rgbd_available": bool(rgb and depth and observation["rgbd_available"]),
            "full_depth_positive_finite_fraction": valid_fraction, "raster_shape_hw": shape,
            "detection_scheduled": pred["prediction_scheduled"], "detection_status": observation["yolo_status"],
            "prediction_valid": valid, "prediction_mask": inputs.archive("E02B", observation["yolo_mask"]),
            "bbox_xywh": current_bbox, "confidence": observation["confidence"], "predicted_mask_pixels": pred["mask_area"] if valid else None,
            "predicted_support_depth_valid_ratio": observation["depth_valid_ratio"],
            "surface_centroid_camera_optical_m": observation["surface_centroid_m"],
            "bbox_iou_to_previous_delivered_prediction": bbox_iou(last_bbox, current_bbox),
            "tracking_status": observation["track_status"], "tracking_age_s": observation["tracking_age_s"],
            "inference_elapsed_wall_s": pred["prediction_time_wall_s"],
        })
        if valid:
            last_bbox = current_bbox
    ordered_clock(result, "source_step", field="E02B exposure")
    ordered_clock(result, "delivery_step", field="E02B release")
    return result, gt


def e02_tactile(inputs, trial, condition):
    prefix = f"{B}/sensor_observation/{condition}/{trial}/"
    samples = inputs.rows("E02B", prefix + "tactile_samples.jsonl")
    attempts = inputs.rows("E02B", prefix + "tactile_attempts.jsonl")
    result = []
    for item in samples:
        src, dst, payload = item["physics_step"], item["delivery_step"], item["tactile_observation"]
        exact_clock(item["timestamp_sim"], src)
        exact_clock(item["delivery_timestamp_sim"], dst)
        quality = payload["quality"]
        require(quality["observation_available"] and src <= dst, "Tactile source released out of order")
        result.append({
            "source_step": src, "source_time_s": item["timestamp_sim"], "delivery_step": dst,
            "delivery_time_s": item["delivery_timestamp_sim"],
            "left": payload["virtual_tactile_left"], "right": payload["virtual_tactile_right"],
            "valid_left": payload["valid_mask"][0], "valid_right": payload["valid_mask"][1],
            "saturated": quality["saturation"], "calibration_valid": quality["calibration_valid"],
            "abstract_left_right_mapping": quality["mapping_valid"],
            "timestamp_scope": "archived synthetic tactile scheduler",
        })
    ordered_clock(result, "delivery_step", field="E02B tactile")
    return result, attempts


def r27_build(inputs, label, trial):
    base = f"runs/{trial}/physics" if label == "GRIP" else "native_runs/fixed_close/physics"
    prefix = base + "/rgbd"
    rows = inputs.rows(label, f"{prefix}/frames.jsonl")
    native = inputs.rows(label, base + "/round_00/trajectory.jsonl")
    public, supervision = {}, {}
    for item in native:
        k, t, m = item["real_mj_step_calls"], item["simulation_time_sec"], item["measurement"]
        require(k == len(public) + 1, "r27 original step gap")
        exact_clock(t, k)
        public[k] = {"step": k, "time_s": t, "joint_position": m["joint_qpos"], "joint_velocity": m["joint_qvel"],
                     "written_reference": m["ctrl"], "actual_opening_m": m["aperture_m"]}
        total = {"Link7": 0., "Link8": 0.}
        for c in m["contact_pairs"]:
            for name in total:
                if {c["body1"], c["body2"]} == {"diagnostic_target", name} and c["distance_m"] <= 0 and c["normal_force_n"] > 1e-6:
                    total[name] += c["normal_force_n"]
        supervision[k] = {"step": k, "time_s": t,
                          "contact_label": side_name(total["Link7"] > 0, total["Link8"] > 0), "label_valid": True,
                          "left_force_n": total["Link7"], "right_force_n": total["Link8"], "stage": item["phase"],
                          "source_contact_cutoff_n": 1e-6}
    model = inputs.frozen.confirm(SRC[label] / base / "scene/model.xml")
    visual = []
    for row in rows:
        t, fid = row["simulation_time_sec"], row["frame_index"]
        step = round(t / DT)
        exact_clock(t, step)
        require(row["model_sha256"] == model["sha256"], "r27 model changed")
        rgb = inputs.archive(label, f"{prefix}/{fid:06d}.jpg")
        depth = inputs.archive(label, f"{prefix}/{fid:06d}.depth.npy")
        fraction, shape = inputs.depth_fraction(depth)
        visual.append({
            "frame_id": fid, "source_step": step, "source_time_s": t, "delivery_step": None, "delivery_time_s": None,
            "delivery_scope": "display archive only; no estimator handoff", "native_camera": row["camera"],
            "regular_sample": True, "rgb": rgb, "depth": depth, "rgbd_available": bool(rgb and depth),
            "full_depth_positive_finite_fraction": fraction, "raster_shape_hw": shape,
            "detection_scheduled": False, "detection_status": "not_run_for_r27_component_object",
            "prediction_valid": False, "prediction_mask": None, "bbox_xywh": None, "confidence": None,
            "predicted_mask_pixels": None, "predicted_support_depth_valid_ratio": None,
        })
    if label == "GRIP":
        source = inputs.rows(label, base + "/research/abstract_delivery.jsonl")
        attempts = inputs.rows(label, base + "/research/abstract_raw.jsonl")
        inputs.frozen.path(label, base + "/research/online_decisions.jsonl")
        observer = inputs.data(label, base + "/research/observer_summary.json")
        require(observer["physical_steps_seen"] == len(public), "r27 GRIP recorded clock mismatch")
        clock_scope = "GRIP actual in-process synthetic tactile arrival measured separately"
    else:
        source = inputs.rows(label, "research/native_sensor/abstract_tactile_observations.jsonl")
        attempts = [{"source_step": 0, "source_time_s": 0., "attempt_status": "not_observed"}]
        clock_scope = "REUSE offline synthetic tactile emission, earlier r27 duplicate of G0"
    tactile = []
    for packet in source:
        exact_clock(packet["source_time_s"], packet["source_step"])
        exact_clock(packet["delivery_time_s"], packet["delivery_step"])
        tactile.append({
            "source_step": packet["source_step"], "source_time_s": packet["source_time_s"],
            "delivery_step": packet["delivery_step"], "delivery_time_s": packet["delivery_time_s"],
            "source_monotonic_ns": packet.get("source_monotonic_ns"), "delivery_monotonic_ns": packet.get("delivery_monotonic_ns"),
            "left": packet.get("left", packet.get("virtual_tactile_left")),
            "right": packet.get("right", packet.get("virtual_tactile_right")),
            "valid_left": packet["valid_left"], "valid_right": packet["valid_right"], "calibration_valid": False,
            "abstract_left_right_mapping": True, "saturated": None, "timestamp_scope": clock_scope,
        })
    ordered_clock(visual, "source_step", field="r27 native presentation timestamps")
    ordered_clock(tactile, "delivery_step", field="r27 tactile")
    return model, public, supervision, visual, tactile, attempts


def pair(public, visual, tactile, cfg):
    """Use only deliveries at or before a decision. Geometry and labels are absent."""
    camera = [frame for frame in visual if frame["delivery_step"] is not None]
    positives = [frame for frame in camera if frame["prediction_valid"]]
    indices = [ordered_clock(x, "delivery_step") for x in (camera, positives, tactile)]
    stride = round(cfg["decision_interval_s"] / DT)
    require(stride * DT == cfg["decision_interval_s"], "Decision grid is off the physical clock")
    previous_tactile = None
    for k in range(0, max(public) + 1, stride):
        if k not in public:
            continue
        items = []
        for ledger, times in zip((camera, positives, tactile), indices):
            i = bisect_right(times, k) - 1
            item = ledger[i] if i >= 0 else None
            if item is not None:
                require(item["source_step"] <= item["delivery_step"] <= k, "Noncausal decision input")
            items.append(item)
        frame, history, touch = items
        time = public[k]["time_s"]
        age = {name: round((k-item["source_step"])*DT, 12) if item else None
               for name, item in zip(("frame", "positive", "touch"), items)}
        depth = frame["predicted_support_depth_valid_ratio"] if frame else None
        image_valid = bool(frame and frame["rgbd_available"] and age["frame"] <= cfg["visual_time_age_candidate_s"])
        camera_valid = bool(image_valid and frame["prediction_valid"] and depth is not None
                            and depth >= cfg["positive_visual_depth_score_candidate"])
        touch_fresh = age["touch"] is not None and age["touch"] <= cfg["tactile_age_s"]
        left_valid = bool(touch_fresh and touch["valid_left"])
        right_valid = bool(touch_fresh and touch["valid_right"])
        yield {
            "decision_step": k, "decision_time_s": time, "public_physics_step": k,
            "vision": {
                "frame_id": frame["frame_id"] if frame else None, "age_s": age["frame"],
                "source_step": frame["source_step"] if frame else None,
                "delivery_step": frame["delivery_step"] if frame else None,
                "source_time_s": frame["source_time_s"] if frame else None,
                "delivery_time_s": frame["delivery_time_s"] if frame else None,
                "scope": frame["delivery_scope"] if frame else None,
                "rgbd_available": bool(frame and frame["rgbd_available"]), "rgbd_fresh_candidate": image_valid,
                "detection_status": frame["detection_status"] if frame else "no_legal_rgbd_handoff",
                "prediction_valid": bool(frame and frame["prediction_valid"]), "current_candidate_valid": camera_valid,
                "confidence": frame["confidence"] if frame else None,
                "mask_area_px": frame["predicted_mask_pixels"] if frame else None,
                "mask_depth_valid_ratio": depth,
                "full_depth_positive_finite_fraction": frame["full_depth_positive_finite_fraction"] if frame else None,
                "geometric_consistency_bbox_iou": frame.get("bbox_iou_to_previous_delivered_prediction") if frame else None,
                "history_frame_id": history["frame_id"] if history else None, "history_age_s": age["positive"],
                "history_source_step": history["source_step"] if history else None,
                "history_delivery_step": history["delivery_step"] if history else None,
            },
            "tactile": {
                "source_step": touch["source_step"] if touch else None, "delivery_step": touch["delivery_step"] if touch else None,
                "source_time_s": touch["source_time_s"] if touch else None,
                "delivery_time_s": touch["delivery_time_s"] if touch else None, "age_s": age["touch"],
                "left_valid": left_valid, "right_valid": right_valid, "both_valid": left_valid and right_valid,
                "left": touch["left"] if left_valid else None, "right": touch["right"] if right_valid else None,
                "new_sample": bool(touch and touch["source_step"] != previous_tactile),
                "calibration_valid": touch["calibration_valid"] if touch else None,
                "abstract_left_right_mapping": touch["abstract_left_right_mapping"] if touch else None,
                "saturated": touch["saturated"] if touch else None,
                "status": "absent" if touch is None else "expired" if not touch_fresh else
                          "both_valid" if left_valid and right_valid else "incomplete_channels",
            },
        }
        previous_tactile = touch["source_step"] if touch else None


def recovery(visual, labels):
    seen = None
    missing_since = None
    detection = []
    for v in visual:
        if not v["detection_scheduled"]:
            continue
        if v["prediction_valid"]:
            if missing_since is not None:
                detection.append({"last_positive_s": seen, "first_scheduled_miss_s": missing_since,
                                  "recovered_s": v["source_time_s"]})
            missing_since = None
            seen = v["source_time_s"]
        elif seen is not None and missing_since is None:
            missing_since = v["source_time_s"]
    touch = []
    for side, acceptable in [("left", {"left_only_contact", "bilateral_contact"}),
                             ("right", {"right_only_contact", "bilateral_contact"})]:
        previous = False
        contacted = False
        interrupted = None
        for row in labels.values():
            present = row["contact_label"] in acceptable
            if previous and not present and contacted:
                interrupted = row["time_s"]
            elif present and not previous:
                if interrupted is not None:
                    touch.append({"side": side, "physical_loss_s": interrupted, "physical_regain_s": row["time_s"]})
                contacted, interrupted = True, None
            previous = present
    return detection, touch


def tactile_recoveries(data, side):
    since, recoveries = None, []
    armed = False
    for decision in data:
        touch, now = decision["tactile"], decision["decision_time_s"]
        response = touch[side]
        if response is None:
            armed = False
            since = None
        elif response > 0:
            if since is not None:
                recoveries.append({"side": side, "zero_response_s": since, "nonzero_again_s": now})
            armed, since = True, None
        elif armed and since is None:
            since = now
    return recoveries


def assess(data, public, labels, frames, tactile, geometry, cfg):
    """Offline-only linkage and coverage; do not feed output to the learner."""
    exposure = {r["frame_id"]: r for r in geometry}
    end_step = max(public)
    result = []
    exact_overlap = []
    for row in frames:
        step = row["source_step"]
        gt = exposure.get(row["frame_id"])
        if row["prediction_valid"] and step in labels and labels[step]["contact_label"] != "no_contact":
            exact_overlap.append({"frame_id": row["frame_id"], "source_step": step,
                                  "agrees_with_target": gt.get("prediction_target_agrees") if gt else None})
    for label in LABELS:
        for v in (False, True):
            for t in (False, True):
                selected = [d for d in data if labels[d["decision_step"]]["contact_label"] == label
                            and d["vision"]["current_candidate_valid"] == v and d["tactile"]["both_valid"] == t]
                keys = {d["vision"]["frame_id"] for d in selected} - {None}
                available_samples = {d["tactile"]["source_step"] for d in selected if d["tactile"]["both_valid"]}
                age = [d["vision"]["age_s"] for d in selected if d["vision"]["age_s"] is not None]
                supported = {k for k in keys if k in exposure and exposure[k]["prediction_target_agrees"] is True}
                result.append({
                    "label": label, "vision_current_candidate": v, "tactile_valid": t, "decisions": len(selected),
                    "covered_decision_span_s": round(sum(
                        min(cfg["decision_interval_s"], (end_step-d["decision_step"])*DT) for d in selected), 12),
                    "distinct_acquisitions_referenced": len(keys), "distinct_target_matched_acquisitions_referenced": len(supported),
                    "distinct_valid_tactile_samples_referenced": len(available_samples),
                    "nonzero_tactile_decisions": sum(any((d["tactile"][s] or 0) > 0 for s in ("left", "right")) for d in selected),
                    "visual_age_min_s": min(age, default=None), "visual_age_max_s": max(age, default=None),
                    "visual_age_median_s": float(np.median(age)) if age else None,
                })
    detected = [v for v in frames if v["prediction_valid"]]
    physical = next((p for p in labels.values() if p["contact_label"] != "no_contact"), None)
    nonzero = next((t for t in tactile if ((t["left"] or 0) > 0 or (t["right"] or 0) > 0)), None)
    previous = [v for v in detected if physical and v["source_step"] < physical["step"]]
    first = physical["time_s"] if physical else None
    previous_latest = previous[-1]["source_time_s"] if previous else None
    recover_detection, recover_touch = recovery(frames, labels)
    return result, {
        "physical_end_time_s": public[end_step]["time_s"], "physics_records": len(public),
        "decision_records": len(data), "frame_records": len(frames), "regular_frame_records": sum(v["regular_sample"] for v in frames),
        "scheduled_detection_frames": sum(v["detection_scheduled"] for v in frames), "positive_detection_frames": len(detected),
        "target_depth_candidate_pass_frames": sum(v["prediction_valid"] and v["predicted_support_depth_valid_ratio"] is not None
                                                  and v["predicted_support_depth_valid_ratio"] >= cfg["positive_visual_depth_score_candidate"]
                                                  for v in frames),
        "tactile_delivery_records": len(tactile), "exact_contact_prediction_overlap": exact_overlap,
        "physical_contact_span_s": {label: round(sum(p["contact_label"] == label and p["step"] != end_step
                                                   for p in labels.values())*DT, 12) for label in LABELS},
        "first_physical_contact_s": first,
        "first_nonzero_tactile_source_s": nonzero["source_time_s"] if nonzero else None,
        "first_nonzero_tactile_delivery_s": nonzero["delivery_time_s"] if nonzero else None,
        "last_positive_before_first_contact_s": previous_latest,
        "age_at_first_contact_s": round(first - previous_latest, 12) if previous else None,
        "history_age_sweep_contact_decision_counts": {
            str(th): sum(r["vision"]["history_age_s"] is not None and r["vision"]["history_age_s"] <= th
                        and labels[r["decision_step"]]["contact_label"] != "no_contact" for r in data)
            for th in cfg["visual_age_sweep_s"]},
        "detection_recoveries": recover_detection, "physical_contact_loss_regain": recover_touch,
        "available_abstract_response_loss_regain": tactile_recoveries(data, "left") + tactile_recoveries(data, "right"),
        "vision_delivery_calibrated": False, "all_pairs_causally_verified": True,
    }


def write_trial(inputs, name, cohort, source_id, condition, group, public, labels, frames, tactile, attempts, geometry, cfg):
    base = inputs.root / "datasets"
    dense = base / "public_physics" / (source_id + ".jsonl")
    supervision = base / "supervision" / "per_source" / source_id
    if not dense.exists():
        jsonl(dense, public.values())
        jsonl(supervision / "physics_labels.jsonl", labels.values())
        if geometry:
            jsonl(supervision / "geometry_frames.jsonl", geometry)
    root = base / "observations" / name
    data = list(pair(public, frames, tactile, cfg))
    jsonl(root / "visual_events.jsonl", frames)
    jsonl(root / "abstract_deliveries.jsonl", tactile)
    jsonl(root / "tactile_attempts.jsonl", attempts)
    jsonl(root / "paired_decisions.jsonl", data)
    coverage, result = assess(data, public, labels, frames, tactile, geometry, cfg)
    result.update({"name": name, "source_id": source_id, "source_group": group, "cohort": cohort,
                   "condition": condition, "observation_path": str(root.relative_to(inputs.root)),
                   "physics_path": str(dense.relative_to(inputs.root)), "offline_supervision_path": str(supervision.relative_to(inputs.root))})
    columns = {k: result[k] for k in ("name", "source_id", "source_group", "cohort", "condition")}
    return [{**columns, **c} for c in coverage], result


def main(root, cfg, only):
    inputs = Inputs(root)
    split = inputs.data("E02B", f"{RES}/split_and_shortcut_audit.json")
    membership = {trial: name for name, g in split["groups"].items() for trial in g["trial_ids"]}
    folds = {x["fold_id"]: x["groups"] for x in split["diagnostic_folds"]}
    folds["balanced_contact_prototype_candidate"] = split["balanced_contact_prototype_candidate"]["groups"]
    for fold in folds.values():
        flattened = [group for groups in fold.values() for group in groups]
        require(len(flattened) == len(set(flattened)), "A physical source crosses partitions")
    coverage, summaries = [], []
    for trial in sorted(membership):
        if membership[trial] in split["embargo_groups"] or only and trial != only:
            continue
        print("Pair frozen E02B", trial, flush=True)
        dense, public, labels = build_e02_dense(inputs, trial)
        conditions = ["nominal", "delay30", "drop_burst"]
        if trial == "view_contact_01":
            conditions += ["assumed_rgbd_delay", "assumed_local_depth_missing"]
        geometry = None
        for condition in conditions:
            frames, gt = e02_visual(inputs, trial, condition, dense)
            if condition == "nominal":
                geometry = gt
            tactile, attempts = e02_tactile(inputs, trial, condition)
            c, s = write_trial(inputs, f"E02B__{trial}__{condition}", "E02B_CARTON_REAL_001_PROXY", "E02B__"+trial,
                               condition, membership[trial], public, labels, frames, tactile, attempts, geometry, cfg)
            coverage += c
            summaries.append(s)
    if not only or only == "r27":
        for dataset, trial in [("GRIP", f"G{k}") for k in range(5)] + [("REUSE", "fixed_close")]:
            print("Pair archived original r27", dataset, trial, flush=True)
            model, public, labels, frames, tactile, attempts = r27_build(inputs, dataset, trial)
            name = dataset + "__" + trial
            c, s = write_trial(inputs, name, "r27_component_box_interface_only", name, "archived", "r27_shared_checkpoint_family",
                               public, labels, frames, tactile, attempts, [], cfg)
            coverage += c
            summaries.append({**s, "model": model})
    require(summaries, "No usable cohort selected")
    csv_rows(root / "results/coverage_rows.csv", coverage)
    dump(root / "results/pair_summary.json", summaries)
    dump(root / "audit/paired_input_inventory.json", {"checked_sources": list(inputs.frozen.available.values()),
                                                       "copied_payloads": list(inputs.payloads.values())})
    dump(root / "datasets/split_protocol.json", {"formal_split": "HOLD", "group_integrity_verified": True,
        "diagnostic_inherited_folds": folds, "e01_alias_embargo_groups": split["embargo_groups"],
        "r27_scope": "one conservatively grouped checkpoint family; interface-only and excluded from carton diagnostics",
        "static_D405_scope": "no pairing or split assignment",
        "variant_assignment": "all replay variants inherit the complete physical source group"})
    csv_rows(root / "datasets/source_group_registry.csv", [{k: row[k] for k in
                ("name", "source_id", "source_group", "cohort", "condition", "observation_path")} for row in summaries])


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--root", type=Path, required=True)
    parser.add_argument("--config", type=Path, required=True)
    parser.add_argument("--only", help="Optional scratch verification selection by archived trial or r27")
    args = parser.parse_args()
    main(args.root, read(args.config), args.only)

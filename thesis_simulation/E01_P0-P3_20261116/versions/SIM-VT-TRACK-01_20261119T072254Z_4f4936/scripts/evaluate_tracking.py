"""Post-seal evaluation only. This module is never imported by the tracker."""
import argparse
from bisect import bisect_right
from collections import Counter
import csv
import hashlib
import json
import math
from pathlib import Path

import numpy as np


ARCHIVE = Path("/home/zhuyupei/ssd_data/大论文/E01_P0-P3_20261116/versions/SIM-E03-B-VT-01_20261119T024013Z_06829a")
METHODS = ("V0", "V1", "V2")
NO_CONTACT = {"no_contact", "unknown", None}
PROTOCOL = "configs/tracking_experiments.json"
CLOCK_TOLERANCE = 1e-8
DEPTH_LIMIT_M = (0.03, 2.0)


def require(condition, reason):
    if not condition:
        raise RuntimeError(reason)


def digest(path):
    h = hashlib.sha256()
    with path.open("rb") as stream:
        for block in iter(lambda: stream.read(1024 * 1024), b""):
            h.update(block)
    return h.hexdigest()


def read_json(path):
    return json.loads(path.read_text(encoding="utf-8"))


def read_rows(path):
    with path.open(encoding="utf-8") as stream:
        return [json.loads(line) for line in stream if line.strip()]


def write_json(path, data):
    with path.open("x", encoding="utf-8") as stream:
        json.dump(data, stream, ensure_ascii=False, allow_nan=False, indent=2)
        stream.write("\n")


def write_csv(path, rows):
    with path.open("x", newline="", encoding="utf-8") as stream:
        writer = csv.DictWriter(stream, fieldnames=list(rows[0]))
        writer.writeheader()
        writer.writerows(rows)


class VerifiedFiles:
    def __init__(self, root, hashes):
        self.root = root.resolve(strict=True)
        self.hashes = hashes
        self.verified = {}

    def path(self, relative, prefix=None):
        require(isinstance(relative, str), "Missing input path")
        declared = Path(relative)
        require(not declared.is_absolute() and ".." not in declared.parts, "Unsafe input path: " + relative)
        if prefix is not None:
            require(relative.startswith(prefix), "Unexpected input path: " + relative)
        p = (self.root / relative).resolve(strict=True)
        require(self.root in p.parents, "Input escaped evidence root: " + relative)
        if relative not in self.verified:
            got = digest(p)
            require(got == self.hashes.get(relative), "Input checksum disagrees: " + relative)
            self.verified[relative] = got
        return p


def box_xywh(mask):
    y, x = np.nonzero(mask)
    if not len(x):
        return None
    return [int(x.min()), int(y.min()), int(x.max() - x.min() + 1), int(y.max() - y.min() + 1)]


def centroid(mask):
    y, x = np.nonzero(mask)
    return [float(x.mean()), float(y.mean())] if len(x) else None


def box_iou(a, b):
    if a is None or b is None:
        return None
    xa, ya, wa, ha = map(float, a)
    xb, yb, wb, hb = map(float, b)
    if not all(math.isfinite(v) for v in (xa, ya, wa, ha, xb, yb, wb, hb)) or min(wa, ha, wb, hb) <= 0:
        raise RuntimeError("Invalid predictor or reference bbox")
    inter = max(0, min(xa + wa, xb + wb) - max(xa, xb)) * max(0, min(ya + ha, yb + hb) - max(ya, yb))
    return float(inter / (wa * ha + wb * hb - inter))


def region_iou(a, b):
    if a is None or b is None:
        return None
    union = np.count_nonzero(a | b)
    return float(np.count_nonzero(a & b) / union) if union else None


def coverage(prediction, depth_valid, support):
    if prediction is None:
        return None
    region = prediction & support
    n = int(region.sum())
    return float((region & depth_valid).sum() / n) if n else None


def read_mask(store, relative, shape, prefix):
    if relative is None:
        return None
    raw = np.load(store.path(relative, prefix), allow_pickle=False)
    require(raw.shape == shape and raw.dtype == np.bool_, "Mask dtype/raster disagreement: " + relative)
    return raw


def sim_time(step, dt):
    return round(step * dt, 12)


def assert_clock(step, archived, dt, label):
    require(type(step) is int and abs(sim_time(step, dt) - archived) < CLOCK_TOLERANCE,
            "Clock disagreement for " + label)


def detector_quality(event, depth_min):
    ratio = event["predicted_support_depth_valid_ratio"]
    return bool(event["rgbd_available"] and event["detection_scheduled"] and event["prediction_valid"]
                and event["detection_status"] == "detected" and event["prediction_mask"] is not None
                and ratio is not None and ratio >= depth_min)


def live_contact(label):
    return bool(label.get("label_valid")) and label.get("contact_label") not in NO_CONTACT


def motion_distance(a, b):
    diff = np.asarray(a) - np.asarray(b)
    return float(np.linalg.norm(diff)) if len(diff) == 3 and np.isfinite(diff).all() else None


def camera_turn(a, b):
    turn = np.asarray(a).T @ np.asarray(b)
    return float(np.degrees(np.arccos(np.clip((np.trace(turn) - 1) / 2, -1, 1))))


def object_turn(a, b):
    qa, qb = np.asarray(a), np.asarray(b)
    return float(np.degrees(2 * np.arccos(np.clip(abs(np.dot(qa,qb))/(np.linalg.norm(qa)*np.linalg.norm(qb)), 0, 1))))


def source_key(p):
    return (p["source_step"], p["delivery_step"])


def select_released(packets, delivery_steps, step):
    i = bisect_right(delivery_steps, step) - 1
    return packets[i] if i >= 0 else None


def touch_at(packet, step, dt, max_age):
    if packet is None:
        return dict(tactile_source_step=None, tactile_delivery_step=None, tactile_source_time_s=None,
                    tactile_delivery_time_s=None, tactile_status="absent", tactile_age_s=None,
                    tactile_left=None, tactile_right=None, tactile_left_valid=False, tactile_right_valid=False,
                    tactile_valid=False, tactile_nonzero=False)
    src, deliver = source_key(packet)
    require(src <= deliver <= step, "Noncausal synthetic tactile packet")
    age = sim_time(step - src, dt)
    left_valid = bool(packet["valid_left"] and age <= max_age)
    right_valid = bool(packet["valid_right"] and age <= max_age)
    both = left_valid and right_valid
    left, right = packet["left"] if left_valid else None, packet["right"] if right_valid else None
    return dict(tactile_source_step=src, tactile_delivery_step=deliver, tactile_source_time_s=sim_time(src, dt),
                tactile_delivery_time_s=sim_time(deliver, dt), tactile_status="both_valid" if both else
                "expired" if age > max_age else "incomplete_channels", tactile_age_s=age,
                tactile_left=left, tactile_right=right, tactile_left_valid=left_valid,
                tactile_right_valid=right_valid, tactile_valid=both,
                tactile_nonzero=bool(both and (abs(left) > 0 or abs(right) > 0)))


def verify_archive_touch(observed, original):
    keys = {
        "tactile_source_step":"source_step", "tactile_delivery_step":"delivery_step", "tactile_age_s":"age_s",
        "tactile_left":"left", "tactile_right":"right", "tactile_left_valid":"left_valid",
        "tactile_right_valid":"right_valid", "tactile_valid":"both_valid",
    }
    for own, ref in keys.items():
        require(observed[own] == original[ref], "Tactile replay disagrees with archived decision: " + own)


def metrics(cfg, trial, event, row, gt, labels, pred, proposal, depth_valid, support, offline_motion, interval):
    m = row["method"]
    gt_visible = bool(gt.any())
    pred_bbox = row.get("bbox_xywh")
    if pred_bbox is None and pred is not None:
        pred_bbox = box_xywh(pred)
    expected_box = box_xywh(gt)
    pred_center = centroid(pred) if pred is not None else None
    gt_center = centroid(gt)
    iou = region_iou(pred, gt)
    proposal_iou = region_iou(proposal, gt)
    q = cfg["offline_mask_iou_diagnostic_min"]
    tracker_valid = bool(row["tracker_valid"])
    visual_valid = bool(row["visual_valid"])
    is_update = bool(row["is_new_observation"] and row["evidence_kind"]=="tracker")
    current_candidate = tracker_valid and is_update
    initialized = visual_valid and row["evidence_kind"]=="detector"
    tp = bool(current_candidate and gt_visible and iou is not None and iou >= q)
    fp = bool(current_candidate and (not gt_visible or iou is None or iou < q))
    correct_reject = bool(m != "V0" and not visual_valid and (not gt_visible or
                          proposal_iou is not None and proposal_iou < q))
    avoidable_reject = bool(m != "V0" and not visual_valid and gt_visible and
                            proposal_iou is not None and proposal_iou >= q)
    reject_unknown = bool(m != "V0" and not visual_valid and gt_visible and proposal_iou is None)
    prior_available = bool(row["prior_available"])
    aim_dt = cfg["dt_s"]
    evidence = row.get("evidence_source_step")
    prior_age = row.get("visual_observation_age")
    history = row.get("last_detector_success_time")
    if m == "V0":
        classification = "historical_prior_only" if prior_available else "historical_prior_unavailable"
    elif tp:
        classification = "correctly_accepted_update"
    elif fp:
        classification = "incorrectly_accepted_update"
    elif initialized:
        classification = "detector_initialization_or_holding"
    elif correct_reject:
        classification = "correct_reject_target_absent" if not gt_visible else "correct_reject_bad_proposal"
    elif avoidable_reject:
        classification = "rejected_geometrically_usable_proposal"
    else:
        classification = "rejected_visible_no_scored_proposal"
    errors = {
        "mask_iou": iou, "bbox_iou": box_iou(pred_bbox, expected_box),
        "center_error_px": None if pred_center is None or gt_center is None else
            float(math.hypot(pred_center[0] - gt_center[0], pred_center[1] - gt_center[1])),
        "prediction_depth_fraction": coverage(pred, depth_valid, support),
        "proposal_mask_iou": proposal_iou, "supervision_depth_fraction": coverage(gt, depth_valid, support),
    }
    diagnostic_fields = ("feature_count", "tracked_feature_count", "inlier_count", "inlier_ratio",
                         "fb_error_median_px", "fb_error_max_px", "fb_median_px",
                         "reprojection_error_median_px", "reprojection_error_p90_px",
                         "depth_residual_median_m", "depth_residual_p90_m",
                         "depth_support_fraction", "geometric_support_fraction", "quality_score",
                         "anchor_frame_id", "previous_track_frame_id")
    d = row.get("diagnostics") or {}
    aliases = {"feature_count":"features_detected", "tracked_feature_count":"features_forward_backward",
               "inlier_count":"features_inlier_count", "inlier_ratio":"features_inlier_fraction",
               "fb_error_median_px":"forward_backward_error_median_px",
               "fb_median_px":"forward_backward_error_median_px",
               "reprojection_error_median_px":"geometric_projection_error_median_px",
               "depth_residual_median_m":"geometric_depth_error_median_m",
               "depth_support_fraction":"predicted_depth_valid_fraction",
               "geometric_support_fraction":"geometric_consistent_feature_fraction",
               "anchor_frame_id":"last_detector_frame_id"}
    extra = {k:row.get(k, d.get(aliases.get(k,k))) for k in diagnostic_fields}
    extra.update({k:d.get(k) for k in ("ransac_error_median_px","warped_area_retained_fraction",
        "geometric_mask_retained_fraction","geometric_pairs_with_depth","rejected_proposal_stage",
        "preceding_rejection_reason","current_surface_depth_balance_m")})
    return {
        "trial":trial, "method":m, "frame_id":event["frame_id"], "source_step":event["source_step"],
        "source_time_s":sim_time(event["source_step"], aim_dt), "delivery_step":event["delivery_step"],
        "delivery_time_s":sim_time(event["delivery_step"], aim_dt),
        "sample_to_next_sample_s":interval, "detector_scheduled":event["detection_scheduled"],
        "detector_valid":row["detector_valid"], "tracker_valid":tracker_valid, "is_new_observation":row["is_new_observation"],
        "is_new_tracker_update":is_update, "evidence_kind":row["evidence_kind"], "visual_valid":visual_valid,
        "prior_available":prior_available,"prior_fresh":row["prior_fresh"], "evidence_source_step":evidence,
        "evidence_delivery_step":row.get("evidence_delivery_step"), "visual_observation_age":prior_age,
        "last_detector_success_time":history,
        "current_rgb_valid":row["current_rgb_valid"], "current_depth_valid":row["current_depth_valid"],
        "visual_quality_status":row["visual_quality_status"], "visual_reject_reason":row["visual_reject_reason"],
        "prediction_mask":row.get("prediction_mask"), "rejected_proposal_mask":row.get("proposal_mask"),
        "gt_visible_px":int(gt.sum()), "gt_visible_mask":offline_motion["visible_mask"],
        "gt_geometry_status":offline_motion["geometry_status"],
        "gt_fov_truncated":offline_motion["fov_truncated"],
        "gt_in_frame_fraction":offline_motion["in_frame_fraction"],
        "gt_occlusion_pixels":sum(offline_motion["occluder_pixels"].values()),
        "gt_centroid_u_px":gt_center[0] if gt_center else None, "gt_centroid_v_px":gt_center[1] if gt_center else None,
        "pred_centroid_u_px":pred_center[0] if pred_center else None,
        "pred_centroid_v_px":pred_center[1] if pred_center else None,
        "gt_box_x":expected_box[0] if expected_box else None, "gt_box_y":expected_box[1] if expected_box else None,
        "gt_box_w":expected_box[2] if expected_box else None, "gt_box_h":expected_box[3] if expected_box else None,
        "pred_box_x":pred_bbox[0] if pred_bbox else None, "pred_box_y":pred_bbox[1] if pred_bbox else None,
        "pred_box_w":pred_bbox[2] if pred_bbox else None, "pred_box_h":pred_bbox[3] if pred_bbox else None,
        "contact_label":labels[event["source_step"]]["contact_label"],
        "source_physical_contact":live_contact(labels[event["source_step"]]),
        "offline_object_translation_from_previous_exposure_m":offline_motion["object_delta_m"],
        "offline_object_rotation_from_previous_exposure_deg":offline_motion["object_delta_deg"],
        "camera_translation_from_previous_exposure_m":offline_motion["camera_delta_m"],
        "camera_rotation_from_previous_exposure_deg":offline_motion["camera_delta_deg"],
        "classification":classification, "track_tp":tp, "track_fp":fp, "correct_reject":correct_reject,
        "avoidable_reject":avoidable_reject, "reject_accuracy_unknown":reject_unknown, **errors, **extra,
    }


def seal_inputs(root, trials, cfg):
    seal = root / "audit/prediction_seal.json"
    manifest = read_json(seal)
    require(manifest["pre_evaluation"] is True and manifest["all_prediction_writers_exited"] is True,
            "Prediction seal is missing pre-evaluation gate")
    names = [x["trial"] if isinstance(x, dict) else x for x in manifest["trials"]]
    require(set(names) == {r["trial"] for r in trials} and len(names) == len(trials),
            "Prediction seal trial set differs from frozen study")
    hashes = manifest["files_sha256"]
    require(manifest["run_protocol_sha256"] == digest(root / PROTOCOL), "Frozen config differs from prediction seal")
    require(isinstance(hashes, dict) and len(hashes) > 0, "Invalid sealed file inventory")
    predictions = VerifiedFiles(root, hashes)
    for name in hashes:
        predictions.path(name)
    return predictions, {"path":str(seal), "sha256":digest(seal), "sealed_prediction_files":len(hashes)}


def load_trial(archive, trial, cfg, prediction):
    name, source = trial["trial"], trial["source_id"]
    base = "datasets/observations/" + source + "__nominal/"
    vision = read_rows(archive.path(base + "visual_events.jsonl"))
    tactile = read_rows(archive.path(base + "abstract_deliveries.jsonl"))
    decisions = read_rows(archive.path(base + "paired_decisions.jsonl"))
    sdir = "datasets/supervision/per_source/" + source + "/"
    geometry = read_rows(archive.path(sdir + "geometry_frames.jsonl"))
    labels0 = read_rows(archive.path(sdir + "physics_labels.jsonl"))
    frames = [r for r in vision if r["regular_sample"]]
    by_method = {m:{} for m in METHODS}
    for row in read_rows(prediction.path("predictions/" + name + ".jsonl", "predictions/")):
        f, m = row["frame_id"], row["method"]
        require(m in by_method and f not in by_method[m], "Duplicate or unknown tracker frame/method")
        by_method[m][f] = row
    identifiers = {r["frame_id"] for r in frames}
    require(all(set(x) == identifiers for x in by_method.values()), "Tracker did not output exactly all regular samples")
    require(len(vision) == len(geometry), "Incomplete matched visual supervision")
    g = {r["frame_id"]:r for r in geometry}
    labels = {r["step"]:r for r in labels0}
    end_step = max(labels)
    require(len(labels) == end_step + 1, "Dense physical clock cannot be reconciled")
    dt = cfg["dt_s"]
    for event in vision:
        frame = g[event["frame_id"]]
        step, delivery = source_key(event)
        assert_clock(step, event["source_time_s"], dt, "RGB source")
        assert_clock(delivery, event["delivery_time_s"], dt, "RGB release")
        require(step <= delivery <= end_step and frame["regular_sample"] == event["regular_sample"]
                and frame["source_step"] == step and abs(frame["source_time_s"] - event["source_time_s"]) < CLOCK_TOLERANCE,
                "Supervision differs from actual captured frame")
    require(all(a["source_step"] < b["source_step"] and a["delivery_step"] < b["delivery_step"]
                for a, b in zip(frames, frames[1:])), "Ambiguous regular-frame chronological order")
    for k, row in labels.items():
        assert_clock(k,row["time_s"],dt,"physical label")
    for row in tactile:
        src, deliver = source_key(row)
        assert_clock(src, row["source_time_s"], dt, "tactile source")
        assert_clock(deliver, row["delivery_time_s"], dt, "tactile delivery")
        require(src <= deliver <= end_step, "Invalid archived tactile delivery")
    require(all(a["delivery_step"] < b["delivery_step"] for a, b in zip(tactile, tactile[1:])),
            "Ambiguous archived tactile delivery order")
    require([r["decision_step"] for r in decisions] == list(range(0,end_step+1,round(cfg["decision_dt_s"]/dt))),
            "Archival decision clock shape differs")
    for decision in decisions:
        assert_clock(decision["decision_step"],decision["decision_time_s"],dt,"decision")
    return vision, frames, tactile, decisions, g, labels, by_method


def validate_prediction(trial, cfg, row, event, delivered, last_detector):
    for k in ("source_step","delivery_step"):
        require(row[k] == event[k], f"Method {row['method']} rewrote archive clock {k} in {trial}")
    m = row["method"]
    require(type(row["tracker_valid"]) is bool and type(row["is_new_observation"]) is bool,
            "Predictor must distinguish the accepted evidence mode")
    e, p = row.get("evidence_source_step"), row.get("evidence_delivery_step")
    if e is not None or p is not None:
        require(e in delivered and delivered[e] == p and e <= p <= event["delivery_step"],
                "Prediction cites event, future or unarchived exposure")
    kind=row["evidence_kind"]
    visual=row["visual_valid"]
    require(not row["is_new_observation"] or (visual and row.get("prediction_mask") is not None),
            "New visual evidence must preserve an actual mask")
    require(row["detector_valid"] == detector_quality(event,cfg["prediction_depth_min"]), "Detector status changed")
    if row["is_new_observation"]:
        require(e == event["source_step"] and p == event["delivery_step"] and kind in ("tracker","detector"),
                "New visual evidence did not originate from the current legal regular exposure")
    if row["tracker_valid"]:
        require(m in ("V1","V2") and kind=="tracker" and row["is_new_observation"] and not row["detector_valid"],
                "A tracker update must be distinct from the archived detector")
    if m=="V0" and row.get("prediction_mask") is not None:
        require(last_detector is not None and (e,p)==source_key(last_detector) and
                (kind=="detector" or kind=="held_detector" and not row["is_new_observation"]),
                "V0 refreshed or changed a historical detector exposure")
    if kind=="detector":
        require(row["detector_valid"] and e==event["source_step"],"Initialization lacks current original detector identity")
    if e is not None:
        require(abs(row["visual_observation_age"]-sim_time(event["delivery_step"]-e,cfg["dt_s"]))<CLOCK_TOLERANCE,
                "Evidence age was refreshed without a new exposure")
    detector_clock=row["last_detector_success_time"]
    require((detector_clock is None and last_detector is None) or
            (detector_clock is not None and last_detector is not None and
             abs(detector_clock-last_detector["source_time_s"])<CLOCK_TOLERANCE),
            "Tracker changed the most recent original detector success")


def trial_eval(trial, cfg, archive, prediction):
    name = trial["trial"]
    vision, frames, tactile, decisions, geometry, labels, by_method = load_trial(archive, trial, cfg, prediction)
    dt = cfg["dt_s"]
    tactile_ttl = cfg["tactile_age_s"]
    visual_ttl = cfg["baseline_visual_diagnostic_age_s"]
    depth_min = cfg["prediction_depth_min"]
    end_step = max(labels)
    shape = tuple(frames[0]["raster_shape_hw"])
    input_support = None
    support_path = None
    detector_last = None
    last_detector_mask = None
    frame_output = []
    frame_index = {}
    previous = None
    delivered = {}
    for i, f in enumerate(frames):
        reg = geometry[f["frame_id"]]
        now_step = f["source_step"]
        delivered[now_step] = f["delivery_step"]
        if detector_quality(f, depth_min):
            detector_last = f
            last_detector_mask = read_mask(archive, f["prediction_mask"], shape, "datasets/raw/")
        gt = read_mask(archive, reg["visible_mask"], shape, "datasets/supervision/")
        require(int(gt.sum()) == reg["visible_px"], "GT asset disagrees with archived visible pixel count")
        depth = np.load(archive.path(f["depth"], "datasets/raw/"),allow_pickle=False)
        require(depth.shape == shape and np.issubdtype(depth.dtype, np.floating), "Invalid archived meter depth raster")
        if support_path != f["support_mask"]:
            support_path = f["support_mask"]
            input_support = read_mask(archive, support_path, shape, "datasets/raw/")
        d_min, d_max = DEPTH_LIMIT_M
        valid = np.isfinite(depth) & (depth >= d_min) & (depth <= d_max)
        movement = {**reg,"object_delta_m":None,"object_delta_deg":None,"camera_delta_m":None,"camera_delta_deg":None}
        if previous is not None:
            prev_gt = geometry[previous["frame_id"]]["object_pose"]
            obj = reg["object_pose"]
            camera, prev_cam = f["camera_pose"], previous["camera_pose"]
            movement.update(object_delta_m=motion_distance(obj["position_m"],prev_gt["position_m"]),
                            object_delta_deg=object_turn(obj["quaternion_wxyz"],prev_gt["quaternion_wxyz"]),
                            camera_delta_m=motion_distance(camera["position_m"],prev_cam["position_m"]),
                            camera_delta_deg=camera_turn(camera["R_world_from_optical"],prev_cam["R_world_from_optical"]))
        previous = f
        end = frames[i+1]["source_step"] if i+1<len(frames) else end_step
        interval = sim_time(max(0, end - now_step), dt)
        for m in METHODS:
            row = by_method[m][f["frame_id"]]
            validate_prediction(name, cfg, row, f, delivered, detector_last)
            pred=read_mask(prediction,row.get("prediction_mask"),shape,"predictions/")
            proposal=read_mask(prediction,row.get("proposal_mask"),shape,"predictions/")
            if row["evidence_kind"] in ("detector","held_detector"):
                require(pred is not None and last_detector_mask is not None and np.array_equal(pred,last_detector_mask),
                        "A detector seed or V0 mask differs from the original archived mask")
            if proposal is not None:
                require(not row["visual_valid"] and pred is None,"Rejected diagnostic proposal entered prediction outputs")
            item=metrics(cfg,name,f,row,gt,labels,pred,proposal,valid,input_support,movement,interval)
            frame_output.append(item)
            frame_index[m, f["frame_id"]] = item

    tsteps = [t["delivery_step"] for t in tactile]
    vsteps = [f["delivery_step"] for f in frames]
    eligible_detectors = [f for f in frames if detector_quality(f, depth_min)]
    dsteps = [f["delivery_step"] for f in eligible_detectors]
    timeline=[]
    for i,base in enumerate(decisions):
        k=base["decision_step"]
        duration=sim_time((decisions[i+1]["decision_step"] if i+1<len(decisions) else end_step)-k,dt)
        physical=labels[k]
        touch=touch_at(select_released(tactile,tsteps,k),k,dt,tactile_ttl)
        verify_archive_touch(touch,base["tactile"])
        latest=select_released(frames,vsteps,k)
        history=select_released(eligible_detectors,dsteps,k)
        detector_age=sim_time(k-history["source_step"],dt) if history is not None else None
        stale=detector_age is not None and detector_age > visual_ttl
        detector_current=bool(latest and history and latest["frame_id"]==history["frame_id"]
                              and detector_age<=visual_ttl)
        contact=live_contact(physical)
        for m in METHODS:
            frame=frame_index[m,latest["frame_id"]] if latest else None
            age=None
            if frame and frame["evidence_source_step"] is not None:
                src, arrival = frame["evidence_source_step"], frame["evidence_delivery_step"]
                require(src<=arrival<=k,"Decision consumed a future tracking result")
                age=sim_time(k-src,dt)
            current=bool(frame and frame["tracker_valid"] and frame["is_new_tracker_update"]
                         and age is not None and age<=visual_ttl and frame["current_rgb_valid"])
            overlap=current and touch["tactile_nonzero"]
            have_truth=overlap and frame["track_tp"]
            rgbd=bool(overlap and frame["current_depth_valid"] and frame["prediction_depth_fraction"] is not None
                      and frame["prediction_depth_fraction"]>=depth_min)
            timeline.append({
                "trial":name,"method":m,"decision_step":k,"decision_time_s":sim_time(k,dt),
                "decision_interval_s":duration,"contact_label":physical["contact_label"],
                "physical_contact":contact,"physical_stage":physical["stage"],**touch,
                "detector_current_valid":detector_current,"tracker_current_valid":current,
                "historical_archived_detector_current_valid":base["vision"]["current_candidate_valid"],
                "tracker_qualified_at_source":bool(frame and frame["track_tp"]),
                "last_detector_frame_id":history["frame_id"] if history else None,
                "last_detector_success_time":sim_time(history["source_step"],dt) if history else None,
                "last_detector_age_s":detector_age,"stale_prior_available":stale,
                "latest_frame_id":latest["frame_id"] if latest else None,
                "latest_regular_source_step":latest["source_step"] if latest else None,
                "latest_regular_delivery_step":latest["delivery_step"] if latest else None,
                "latest_regular_rgbd_age_s":sim_time(k-latest["source_step"],dt) if latest else None,
                "tracker_evidence_frame_id":latest["frame_id"] if current else None,
                "vision_delivery_scope":latest["delivery_scope"] if latest else None,
                "visual_observation_age":age,
                "tracker_rgb_nonzero_overlap":overlap,
                "tracker_rgb_nonzero_supervised_overlap":have_truth,
                "tracker_rgbd_nonzero_overlap":rgbd,
                "tracker_rgbd_nonzero_supervised_overlap":bool(rgbd and frame["track_tp"]),
                "tracker_contact_nonzero_supervised_overlap":bool(have_truth and contact),
                "tracker_overlap_acquired_during_contact":bool(have_truth and frame["source_physical_contact"]),
                "detector_rgb_nonzero_overlap":bool(detector_current and touch["tactile_nonzero"]),
                "stale_prior_only_nonzero_overlap":bool(stale and touch["tactile_nonzero"] and not current and not detector_current),
                "visual_unavailable_tactile_valid":bool(not current and not detector_current and touch["tactile_valid"]),
                "visual_unavailable_tactile_nonzero":bool(not current and not detector_current and touch["tactile_nonzero"]),
                "offline_mask_iou_at_latest_source":frame["mask_iou"] if frame else None,
                "visual_quality_status":frame["visual_quality_status"] if frame else "no_legal_frame",
                "visual_reject_reason":frame["visual_reject_reason"] if frame else "no_legal_frame",
            })

    source_ids = {x["frame_id"] for x in frames}
    all_pos = [e for e in vision if detector_quality(e,depth_min)]
    contact = next((x for x in labels.values() if live_contact(x)),None)
    nonzero = next((x for x in tactile if touch_at(x,x["delivery_step"],dt,tactile_ttl)["tactile_nonzero"]),None)
    later_miss = next((x for x in vision if x["source_step"]==5000),None) if name=="view_contact_01" else None
    if name=="view_contact_01":
        require(all_pos[-1]["source_step"]==3000 and contact["step"]==4961 and nonzero["delivery_step"]==4965,
                "Primary frozen event identities changed")
        require(later_miss["detection_scheduled"] and later_miss["detection_status"]=="no_detection"
                and geometry[later_miss["frame_id"]]["visible_px"]>0, "Primary negative control changed")
    anchors={
        "role":trial["role"], "entire_archive_exposures_or_event_frames":len(vision),
        "regular_exposures_evaluated":len(source_ids), "event_annotation_frames_excluded":len(vision)-len(source_ids),
        "excluded_annotation_frame_ids":[x["frame_id"] for x in vision if not x["regular_sample"]],
        "last_quality_detector_frame":all_pos[-1]["frame_id"] if all_pos else None,
        "last_quality_detector_step":all_pos[-1]["source_step"] if all_pos else None,
        "last_quality_detector_time_s":sim_time(all_pos[-1]["source_step"],dt) if all_pos else None,
        "first_physical_contact":contact,
        "first_bilateral_contact":next((x for x in labels.values() if x["contact_label"]=="bilateral_contact"),None),
        "first_valid_nonzero_abstract_tactile":nonzero,
        "frozen_10_s_scheduled_miss":None if later_miss is None else {
            "frame_id":later_miss["frame_id"],"source_step":later_miss["source_step"],
            "detector_status":later_miss["detection_status"],"regular_sample":later_miss["regular_sample"],
            "visible_px_offline":geometry[later_miss["frame_id"]]["visible_px"]},
        "first_nonzero_tactile_decision_step":next((x["decision_step"] for x in timeline if x["tactile_nonzero"]),None),
        "most_recent_regular_frame_at_first_contact":next((f for f in reversed(frames) if contact is not None and
                       f["delivery_step"]<=contact["step"]),None),
        "first_regular_frame_at_or_after_contact":next((f for f in frames if contact is not None and
                        f["source_step"]>=contact["step"]),None),
        "most_recent_regular_frame_at_first_nonzero_touch":next((f for f in reversed(frames) if nonzero is not None and
                       f["delivery_step"]<=nonzero["delivery_step"]),None),
        "regular_exposure_clock": "sealed materialized nominal replay; online render, inference and estimator latency not measured",
    }
    return frame_output,timeline,anchors


def durations(rows, flag):
    return round(sum(x["decision_interval_s"] for x in rows if x[flag]),9)


def frame_duration(rows, flag):
    return round(sum(x["sample_to_next_sample_s"] for x in rows if x[flag]),9)


def max_continuous(rows, key):
    best = 0.
    active = 0.
    for row in rows:
        active = active+row["decision_interval_s"] if row[key] else 0.
        best = max(best,active)
    return round(best,9)


def exposure_ids(rows,key):
    return sorted({x["latest_frame_id"] for x in rows if x[key] and x["latest_frame_id"] is not None})


def number_stats(vals):
    vals = [x for x in vals if x is not None]
    if not vals:
        return {"sample_count":0,"median":None,"p90":None,"min":None,"max":None}
    return {"sample_count":len(vals),"median":float(np.median(vals)),"p90":float(np.percentile(vals,90)),
            "min":float(min(vals)),"max":float(max(vals))}


def summarize_method(frames, decisions, anchor, method, cfg):
    contact = anchor["first_physical_contact"]
    before = [f for f in frames if contact is not None and
              f["source_step"] < contact["step"] and f["tracker_valid"] and f["is_new_tracker_update"]]
    after = [f for f in frames if f["source_physical_contact"]]
    first_init = next((f for f in frames if f["evidence_kind"]=="detector" and f["visual_valid"]),None)
    last_det = anchor["last_quality_detector_step"]
    focus = [f for f in frames if last_det is not None and f["source_step"]>last_det]
    focus_decisions = [x for x in decisions if last_det is not None and x["decision_step"]>last_det]
    fail_after_final = next((f for f in focus if method!="V0" and not f["visual_valid"]),None)
    qual = [f for f in frames if f["track_tp"]]
    assigned_durations = ("correct_reject","track_tp","track_fp","avoidable_reject","reject_accuracy_unknown")
    overlaps = ("detector_rgb_nonzero_overlap", "tracker_rgb_nonzero_overlap",
                "tracker_rgb_nonzero_supervised_overlap", "tracker_rgbd_nonzero_overlap",
                "tracker_rgbd_nonzero_supervised_overlap", "tracker_contact_nonzero_supervised_overlap",
                "tracker_overlap_acquired_during_contact","stale_prior_only_nonzero_overlap",
                "visual_unavailable_tactile_valid","visual_unavailable_tactile_nonzero")
    return {
        "regular_samples":len(frames),"contact_regular_samples":len(after),
        "first_initialization_frame":first_init["frame_id"] if first_init else None,
        "first_reject_after_last_detector":{k:fail_after_final[k] for k in
                    ("frame_id","source_step","source_time_s","visual_reject_reason","gt_geometry_status","gt_visible_px")}
                    if fail_after_final else None,
        "last_accepted_update_before_contact":{k:before[-1][k] for k in ("frame_id","source_step","source_time_s","mask_iou",
                        "center_error_px","visual_quality_status")} if before else None,
        "last_accurate_update":{k:qual[-1][k] for k in ("frame_id","source_step","source_time_s","mask_iou",
                        "center_error_px","contact_label")} if qual else None,
        "all_scored_masks_iou":number_stats(f["mask_iou"] for f in frames),
        "all_scored_bboxes_iou":number_stats(f["bbox_iou"] for f in frames),
        "all_scored_mask_center_error_px":number_stats(f["center_error_px"] for f in frames),
        "accepted_update_iou":number_stats(f["mask_iou"] for f in frames if f["tracker_valid"] and f["is_new_tracker_update"]),
        "contact_scored_masks_iou":number_stats(f["mask_iou"] for f in after),
        "frames_after_last_detector":len(focus),
        "accepted_new_updates_after_last_detector":sum(f["tracker_valid"] and f["is_new_tracker_update"] for f in focus),
        "accurate_updates_after_last_detector":sum(f["track_tp"] for f in focus),
        "contact_new_updates_accepted":sum(f["tracker_valid"] and f["is_new_tracker_update"] for f in after),
        "contact_new_updates_accurate":sum(f["track_tp"] for f in after),
        "frame_classification_counts":dict(Counter(f["classification"] for f in frames)),
        "classification_after_last_detector":dict(Counter(f["classification"] for f in focus)),
        "classified_exposure_interval_s":{k:frame_duration(frames,k) for k in assigned_durations},
        "rejection_reasons":dict(Counter((f["visual_reject_reason"] or "none") for f in frames
                         if method!="V0" and not f["visual_valid"])),
        "regular_supervision_fov_truncated_frames":sum(bool(f["gt_fov_truncated"]) for f in frames),
        "regular_supervision_zero_visible_frames":sum(not f["gt_visible_px"] for f in frames),
        "accepted_track_decision_mask_accuracy_s":round(sum(d["decision_interval_s"] for d in decisions
               if d["tracker_current_valid"] and d["tracker_qualified_at_source"]),9),
        "accepted_track_decision_false_accept_s":round(sum(d["decision_interval_s"] for d in decisions
               if d["tracker_current_valid"] and not d["tracker_qualified_at_source"]),9),
        "decision_overlap":{k:{"decision_rows":sum(bool(x[k]) for x in decisions),
                              "sum_s":durations(decisions,k),"max_continuous_s":max_continuous(decisions,k),
                              "unique_regular_frame_ids":exposure_ids(decisions,k),
                              "unique_paired_tactile_source_steps_count":len({x["tactile_source_step"] for x in decisions
                                                                             if x[k] and x["tactile_source_step"] is not None}),
                              "unique_historical_detector_frame_ids":sorted({x["last_detector_frame_id"] for x in decisions
                                                                      if x[k] and x["last_detector_frame_id"] is not None})} for k in overlaps},
        "after_last_detector_overlap":{k:{"sum_s":durations(focus_decisions,k),
                            "unique_regular_frame_ids":exposure_ids(focus_decisions,k)} for k in overlaps},
        "first_contact_side_in_trial":contact["contact_label"] if contact else None,
        "score_threshold_offline":cfg["offline_mask_iou_diagnostic_min"],
    }


def output_audit(root, verdict):
    out = root / "evaluation"
    require(not out.exists() or not any(out.iterdir()), "Evaluation directory not empty; preserving previous results")
    cfg = read_json(root / PROTOCOL)
    require(cfg["dt_s"]==.002 and cfg["decision_dt_s"]==.01
            and cfg["baseline_visual_diagnostic_age_s"]==.20, "Frozen time bases changed")
    archive_inventory = (ARCHIVE / "SHA256SUMS").read_text(encoding="utf-8")
    archive = VerifiedFiles(ARCHIVE,dict(line.split("  ",1)[::-1] for line in archive_inventory.splitlines() if line))
    old_cfg = read_json(archive.path("configs/diagnostic_protocol.json"))
    # Retain the frozen archive gates as provenance for the sensor timebase.
    require(old_cfg["visual_time_age_candidate_s"]==cfg["baseline_visual_diagnostic_age_s"],"Age gate was modified")
    cfg["tactile_age_s"]=old_cfg["tactile_age_s"]
    cfg["prediction_depth_min"]=old_cfg["positive_visual_depth_score_candidate"]
    trials=cfg["trials"]
    prediction,seal=seal_inputs(root,trials,cfg)
    with archive.path("datasets/source_group_registry.csv").open(newline="", encoding="utf-8") as stream:
        registry={r["source_id"]:r["source_group"] for r in csv.DictReader(stream)
                  if r["cohort"]=="E02B_CARTON_REAL_001_PROXY" and r["condition"]=="nominal"}
    groups=[registry[t["source_id"]] for t in trials]
    require(len(groups)==len(set(groups)), "Declared controls share a physical source group")
    out.mkdir(exist_ok=True)
    frame_rows, decision_rows = [], []
    by_trial={}
    for item, group in zip(trials, groups):
        frames, decisions, anchor=trial_eval(item,cfg,archive,prediction)
        anchor["source_group"]=group
        frame_rows.extend(frames)
        decision_rows.extend(decisions)
        name=item["trial"]
        by_trial[name]={"anchors":anchor,
                        "methods":{m:summarize_method([x for x in frames if x["method"]==m],
                               [x for x in decisions if x["method"]==m],anchor,m,cfg) for m in METHODS}}
    write_csv(out/"frame_metrics.csv",frame_rows)
    write_csv(out/"decision_timeline.csv",decision_rows)
    write_json(out/"summary.json",{
        "scope":"post-seal evaluation; overlay of original archived nominal simulation delivery clocks only",
        "verdict":verdict,
        "thresholds":{"mask_match_iou_min":cfg["offline_mask_iou_diagnostic_min"],
                      "visual_age_s":cfg["baseline_visual_diagnostic_age_s"],"tactile_age_s":cfg["tactile_age_s"],
                      "depth_fraction_min_detector":cfg["prediction_depth_min"]},
        "duration_scope":"source-step hold interval for image metrics, original 100 Hz decision-step intervals for synchronous availability; last archived step supplies no unobserved tail",
        "rejections":"target invisible or available proposed mask below offline IoU gate is a verified correct rejection; no scored proposal and visible target is unresolved",
        "center_scope":"arithmetic mean of nonzero pixel coordinates in each visible-region mask; comparisons in same exposure raster",
        "sealed_prediction_sha256":seal, "trial_count":len(trials), "trial_results":by_trial,
        "frame_rows":len(frame_rows), "decision_rows":len(decision_rows),
        "n_physical_sources_reused":len(set(groups)),
        "physical_sources_with_qualified_contact_track": {m:sum(
             t["methods"][m]["decision_overlap"]["tracker_contact_nonzero_supervised_overlap"]["sum_s"]>0
             for t in by_trial.values()) for m in METHODS},
        "decision_overlap_exposure_scope":"unique latest regular frame IDs are associated clock positions. Only the tracker overlap tiers count updated visual exposures. A stale overlap gets its actual held visual origins in unique_historical_detector_frame_ids.",
        "mj_steps":0,"new_rendered_frames":0,"actual_online_delivery_measured":False,
    })
    write_json(out/"evaluation_input_lineage.json",{
        "source_vt_version":str(ARCHIVE),
        "sha256_of_source_checksum_ledger":digest(ARCHIVE/"SHA256SUMS"),
        "validated_archived_inputs":archive.verified,"validated_predictions":prediction.verified,
        "sealed_prediction_reference":seal,
    })


if __name__ == "__main__":
    cli=argparse.ArgumentParser(description=__doc__)
    cli.add_argument("--root",type=Path,required=True)
    cli.add_argument("--verdict",default="diagnostic, not formal admission")
    args=cli.parse_args()
    output_audit(args.root.resolve(strict=True),args.verdict)

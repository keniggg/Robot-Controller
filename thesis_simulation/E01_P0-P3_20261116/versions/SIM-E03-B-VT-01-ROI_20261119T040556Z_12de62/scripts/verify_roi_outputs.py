"""Independently verify saved frozen full-image and ROI artifacts without inference."""
import argparse
from collections import Counter
import csv
from datetime import datetime, timezone
import hashlib
import json
from pathlib import Path

import cv2
import numpy as np

IDS = {
    "right_02": [73, 74, 75],
    "view_contact_01": [95, 157, 158, 159, 168, 169, 170],
}
SHAPE = (489, 653)


def require(condition, reason):
    if not condition:
        raise RuntimeError(reason)


def sha(path):
    result = hashlib.sha256()
    with Path(path).open("rb") as stream:
        for block in iter(lambda: stream.read(1 << 20), b""):
            result.update(block)
    return result.hexdigest()


def get(path):
    return json.loads(path.read_text(encoding="utf-8"))


def bool_csv(value):
    require(value in {"True", "False"}, "Unexpected Boolean in paired table")
    return value == "True"


def check_depth(root, frame, trace, target):
    if not trace["mask_original"]:
        require(trace["prediction_depth"] is None and trace["bbox_xywh_original"] is None
                and not trace["frozen_acceptance"], "Maskless decline reported depth or accepted box")
        return None, None
    pred = np.load(root / trace["mask_original"], allow_pickle=False)
    require(pred.shape == SHAPE and pred.dtype == np.bool_ and pred.any(), "Accepted mask raster invalid")
    depth = np.load(root / frame["images"]["depth_path"]["released"], allow_pickle=False)
    support = np.load(root / frame["images"]["depth_support_mask"]["released"], allow_pickle=False)
    require(depth.shape == support.shape == SHAPE and support.dtype == np.bool_
            and np.issubdtype(depth.dtype, np.floating), "Depth and support raster mismatch")
    inside = pred & support
    n = inside.sum()
    valid = inside & np.isfinite(depth) & (depth >= .03) & (depth <= 2.0)
    depth_ratio = float(valid.sum() / n) if n else None
    target_iou = float((pred & target).sum() / (pred | target).sum())
    require(trace["prediction_depth"]["valid_depth_ratio"] == depth_ratio,
            "Original full-mask predicted support depth ratio mismatch")
    return depth_ratio, target_iou


def check_trace(root, trace_path, rectangle, target):
    row = get(trace_path)
    with np.load(trace_path.parent / "candidate_trace.npz", allow_pickle=False) as arr:
        candidate_p = arr["class_probabilities"][:, 0]
        raw = arr["candidate_xyxy_local_clipped"]
        full = arr["candidate_xyxy_original_clipped"]
        shift = np.array([rectangle[0], rectangle[1], rectangle[0], rectangle[1]], dtype=np.float32)
        require(np.array_equal(full, raw + shift), "Raw box remap differs from exact ROI translation")
        require(np.array_equal(candidate_p > 0.50, arr["confidence_pass"]), "Frozen confidence mask mismatch")
        nms = row["native_nms"]
        require(nms["decoded_rows"] == len(candidate_p)
                and nms["after_conf"] == (candidate_p > .5).sum()
                and nms["max_class_probability"] == float(candidate_p.max())
                and nms["after_nms"] == len(arr["nms_kept_ids"]),
                "Trace receipts differ from raw row count, score, or thresholds")
        y, x = target.nonzero()
        gt = [x.min(), y.min(), x.max()+1, y.max()+1]
        overlap_x = np.maximum(0, np.minimum(full[:, 2], gt[2]) - np.maximum(full[:, 0], gt[0]))
        overlap_y = np.maximum(0, np.minimum(full[:, 3], gt[3]) - np.maximum(full[:, 1], gt[1]))
        overlap = overlap_x * overlap_y
        predicted_area = (full[:, 2] - full[:, 0]) * (full[:, 3] - full[:, 1])
        union = predicted_area + (gt[2]-gt[0]) * (gt[3]-gt[1]) - overlap
        score = overlap / union
        relevant = arr["finite_decode"] & (score >= .5)
        ok = relevant & (candidate_p > .5)
        report = {"decoded": len(candidate_p), "box_compatible": int(relevant.sum()),
                  "box_compatible_above_conf": int(ok.sum()), "maximum_class_p": float(candidate_p.max()),
                  "highest_score_for_compatible_box": float(candidate_p[relevant].max()) if relevant.any() else None}
    return row, report


def verify(root, output):
    plan = get(root / "configs/frozen_frame_and_roi_plan.json")
    summary = get(root / "results/roi_summary.json")
    require(sha(root / "configs/frozen_frame_and_roi_plan.json") ==
            (root / "audit/frozen_plan.sha256").read_text().split()[0], "Frozen plan hash changed")
    require(plan["roi"]["xyxy_half_open_full_raster"] == [127,151,523,489], "ROI differs from frozen rule")
    x0,y0,x1,y1 = plan["roi"]["xyxy_half_open_full_raster"]
    seals = {}
    for branch in ("A", "B"):
        seal_path = root / f"audit/{branch}_prediction_before_supervision.json"
        seal = get(seal_path)
        require(seal["actual_instrumented_calls"] == 10 and not seal["supervision_read_during_prediction"],
                "Prediction-before-score receipt mismatch")
        for path,digest in seal["file_sha256"].items():
            require(sha(root / path) == digest, "Pre-supervision output digest mismatch")
        seals[branch] = sha(seal_path)
    with (root / "results/paired_A_B_by_frame.csv").open(newline="", encoding="utf-8") as handle:
        rows = {(r["trial"], int(r["frame_id"])): r for r in csv.DictReader(handle)}
    expect = {(trial, fid) for trial, choices in IDS.items() for fid in choices}
    require(set(rows) == expect and len(plan["frames"]) == len(expect) == 10, "Pair identities changed")
    supervised = {}
    for trial in IDS:
        sample = next(frame for frame in plan["frames"] if frame["trial"] == trial)
        path = Path(sample["annotation_index"]["path"])
        require(sha(path) == sample["annotation_index"]["sha256"], "Original frame index digest changed")
        with path.open(encoding="utf-8") as stream:
            supervised[trial] = {r["frame_id"]: r for r in map(json.loads, stream) if r["frame_id"] in IDS[trial]}
    observed = []
    qualify_counts = Counter()
    for frame in plan["frames"]:
        trial,fid = frame["trial"],frame["frame_id"]
        pair = rows[trial,fid]
        frozen = supervised[trial][fid]
        require(frozen["physics_step"] == frame["source_step"] and frozen["timestamp_sim"] == frame["source_time_s"]
                and frozen["contact_state_gt"] == pair["offline_contact"], "Paired clocks or contact labels changed")
        for item in frame["images"].values():
            require(sha(item["path"]) == sha(root / item["released"]) == item["sha256"], "Raw payload bytes differ")
        full = cv2.imread(str(root / frame["images"]["rgb_path"]["released"]), cv2.IMREAD_COLOR)
        crop_path = root / "datasets/crop" / (frame["key"] + ".png")
        crop = cv2.imread(str(crop_path), cv2.IMREAD_COLOR)
        require(full.shape == (*SHAPE,3) and crop.shape == (y1-y0,x1-x0,3) and
                np.array_equal(crop, full[y0:y1,x0:x1]), "ROI crop pixels differ from original image")
        source_root = Path(frame["annotation_index"]["path"]).parent.parents[3]
        target = np.load(source_root / frozen["gt_visible_mask"], allow_pickle=False).astype(bool)
        require(target.shape == SHAPE and target.sum() == int(pair["offline_target_visible_pixels"]),
                "Target mask source raster or pixel count incorrect")
        vals = {}
        for branch in ("A", "B"):
            rect = (0,0,653,489) if branch=="A" else (x0,y0,x1,y1)
            trace_path = root / pair[branch + "_trace"]
            trace, raw_report = check_trace(root, trace_path, rect, target)
            require(trace["rgb_input_sha256"] == sha(root / trace["rgb_actually_used"]), "Wrong traced input SHA")
            ratio,iou = check_depth(root, frame, trace, target)
            q = bool(trace["frozen_acceptance"] and ratio is not None and ratio>=.5 and iou is not None and iou>=.5)
            require(bool_csv(pair[branch+"_qualified"]) == q, "Offline acceptance differs from original mask/depth")
            want_status = "no_prediction_mask" if ratio is None else "pass" if ratio>=.5 else "below_diagnostic_threshold"
            require(pair[branch+"_depth_status"] == want_status, "Depth reason produced without mask")
            if q:
                qualify_counts[(branch, "all")] += 1
                qualify_counts[(branch, "contact")] += pair["offline_contact"] != "none"
            vals[branch] = {"qualified": q, "raw": raw_report, "mask_target_iou": iou,
                            "prediction_support_depth": ratio}
        observed.append({"trial": trial,"frame_id":fid,"contact":pair["offline_contact"],"results":vals})
    groups = {rows[k]["source_group"] for k in expect}
    contacts = [r for r in observed if r["contact"] != "none"]
    require(len(groups) == len(summary["group_counts"]) == 2 and len(contacts) == 9, "Contact or group count differs")
    require(all(qualify_counts[branch, scope] == summary[branch + ("_qualified" if scope=="all" else "_contact_qualified")]
                for branch in ("A","B") for scope in ("all","contact")), "Summary qualified counts differ")
    require(all(r["results"]["A"]["raw"]["box_compatible"] > 0 and not r["results"]["A"]["raw"]["box_compatible_above_conf"]
                and r["results"]["A"]["raw"]["maximum_class_p"] <= .5 for r in contacts),
            "A contact candidate attribution does not match raw arrays")
    result = {"status":"PASS","verified_utc":datetime.now(timezone.utc).isoformat(),
              "source_results_sha256":sha(root/"results/roi_summary.json"),"seal_sha256":seals,
              "paired_frames":len(rows),"contact_frames":len(contacts),"source_groups":sorted(groups),
              "decoded_A_contact_box_compatible_score_range":[
                  float(min(r["results"]["A"]["raw"]["highest_score_for_compatible_box"] for r in contacts)),
                  float(max(r["results"]["A"]["raw"]["highest_score_for_compatible_box"] for r in contacts))],
              "decoded_B_contact_box_compatible_score_range":[
                  float(min(r["results"]["B"]["raw"]["highest_score_for_compatible_box"] for r in contacts)),
                  float(max(r["results"]["B"]["raw"]["highest_score_for_compatible_box"] for r in contacts))],
              "raw_copy_and_crop_exact":True,"trace_box_remap_exact":True,"offline_matches_verified":observed,
              "new_model_calls":0,"new_mj_steps":0}
    with output.open("x", encoding="utf-8") as handle:
        json.dump(result,handle,indent=2,ensure_ascii=False,allow_nan=False)
        handle.write("\n")
    print(f"PASS {len(rows)} pixel-identical pairing inputs, {len(contacts)} contact exposures, {len(groups)} sources")


if __name__ == "__main__":
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument("--root",type=Path,required=True)
    p.add_argument("--output",type=Path,required=True)
    x=p.parse_args()
    verify(x.root,x.output)

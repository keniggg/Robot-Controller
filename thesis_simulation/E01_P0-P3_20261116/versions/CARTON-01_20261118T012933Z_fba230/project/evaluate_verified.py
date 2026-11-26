"""Read back saved predictions and characterize what they measure."""
import argparse
import hashlib
import csv
import json
from pathlib import Path

import cv2
import numpy as np


def read(path):
    return json.loads(path.read_text())


def median(values):
    return float(np.median(values)) if values else None


def main(root):
    base = root.parent.parent
    prior = base / "versions/P3-R_20261117_161035Z_f0056b"
    real = read(root/"datasets/carton_predictions/real/predictions.json")
    simulation = read(root/"datasets/carton_predictions/simulation_v3_verified/predictions.json")
    shape = (489, 653)
    first = next(row for row in real if row["burst"].startswith("A_") and row["frame_id"] == "000000")
    old_mask = np.load(prior/"results/vision_history_probe/predicted_mask.npy", allow_pickle=False)
    old_probe = read(prior/"results/vision_history_probe/availability.json")
    new_mask = np.load(root/first["predicted_mask_path"], allow_pickle=False)
    if first["input_sha256"] != old_probe["source_rgb_sha256"]:
        raise ValueError("historical probe source mismatch")
    same_mask = bool(np.array_equal(new_mask, old_mask))
    support_file = base/"camera_history/quality_analysis/history_masks/rectification_support.npz"
    with np.load(support_file, allow_pickle=False) as archive:
        support = archive["depth_support_mask"].copy()
    tracks = []
    summaries = {}
    for key in sorted({row["burst"] for row in real}):
        rows = [row for row in real if row["burst"] == key]
        rows.sort(key=lambda row: row["frame_id"])
        index_result = []
        previous = None
        for row in rows:
            folder = (root/row["rgb_path"]).parent
            meta = read(folder/"metadata.json")
            stamp = meta["geometry_reference_stamp_ns"]
            current = np.load(root/row["predicted_mask_path"], allow_pickle=False) if row["predicted_mask_path"] else None
            iou = change = depth_median = supported_valid_fraction = None
            if current is not None:
                if previous is not None:
                    iou = float((current & previous[0]).sum()/(current | previous[0]).sum())
                    change = float(np.linalg.norm(np.array(row["centroid_xy"]) - previous[1]))
                selected = current & support
                depth = np.load(root/row["depth_path"], allow_pickle=False)*row["depth_scale_m"]
                valid = selected & (depth > .03) & (depth < 2) & np.isfinite(depth)
                supported_valid_fraction = float(valid.sum()/selected.sum()) if selected.any() else None
                depth_median = float(np.median(depth[valid])) if valid.any() else None
                previous = (current, np.array(row["centroid_xy"]))
            else:
                previous = None
            index_result.append(dict(burst=key, frame_id=row["frame_id"], sample_id=row["sample_id"],
                timestamp_geometry_reference_ns=stamp, detection=row["status"], adjacent_prediction_overlap=iou,
                adjacent_centroid_displacement_px=change, supported_mask_depth_valid_fraction=supported_valid_fraction,
                supported_mask_depth_median_m=depth_median))
        tracks.extend(index_result)
        detections = [row for row in rows if row["status"]=="detected"]
        summaries[key] = dict(sample_count=len(rows), detected=len(detections),
            confidence_median=median([row["confidence"] for row in detections]),
            mask_pixels_median=median([row["mask_pixels"] for row in detections]),
            span_s=(index_result[-1]["timestamp_geometry_reference_ns"]-
                    index_result[0]["timestamp_geometry_reference_ns"])/1e9,
            adjacent_prediction_overlap_median=median([row["adjacent_prediction_overlap"] for row in index_result if row["adjacent_prediction_overlap"] is not None]),
            adjacent_centroid_displacement_median_px=median([row["adjacent_centroid_displacement_px"] for row in index_result if row["adjacent_centroid_displacement_px"] is not None]),
            mask_supported_depth_median_m=median([row["supported_mask_depth_median_m"] for row in index_result if row["supported_mask_depth_median_m"] is not None]),
            supported_depth_valid_fraction_median=median([row["supported_mask_depth_valid_fraction"] for row in index_result if row["supported_mask_depth_valid_fraction"] is not None]))
    estimates = []
    for row in simulation:
        if Path(row["rgb_path"]).parent.parent != Path("datasets/carton_sim_v3"):
            raise ValueError("expected corrected v3 inputs")
        rgb = cv2.imread(str(root/row["rgb_path"]))
        rgb_sha = hashlib.sha256((root/row["rgb_path"]).read_bytes()).hexdigest()
        if rgb_sha != row["rgb_sha256"] or rgb_sha != row["input_sha256"]:
            raise ValueError("unexpected simulation RGB hash")
        target = np.load(root/row["target_mask_path"], allow_pickle=False).astype(bool)
        if target.shape != shape:
            raise ValueError("unexpected shape of simulation mask")
        bounds = cv2.boundingRect(target.astype(np.uint8))
        pred = np.load(root/row["predicted_mask_path"], allow_pickle=False) if row["predicted_mask_path"] else None
        overlap = float((pred & target).sum() / (pred | target).sum()) if pred is not None else (0. if target.any() else None)
        values = rgb[target][:,::-1]
        background = rgb[~target][:,::-1]
        estimates.append(dict(sample_id=row["sample_id"], group=row["group"], condition=row.get("condition"),
            status=row["status"], confidence=row["confidence"], visible_proxy_pixels=int(target.sum()),
            pred_mask_pixels=row["mask_pixels"], bbox_xywh=row["bbox_xywh"],
            raw_detector_counts=row["same_call_ultralytics_output_counts"],
            rejection_reason=row["rejection_reason"],
            proxy_bbox_xywh=bounds, prediction_proxy_iou=overlap,
            prediction_proxy_intersection_pixels=int((pred & target).sum()) if pred is not None else 0,
            target_rgb_mean=values.mean(0).tolist() if target.any() else None, background_rgb_mean=background.mean(0).tolist()))
    old_vision = read(prior/"results/vision/manifest.json")["trials"]
    result = dict(real_by_burst=summaries, real_legacy_A0_reproduction={"same_input":True,
        "mask_pixels":int(new_mask.sum()),"array_equal":same_mask,
        "confidence_matches":first["confidence"]==old_probe["observation"]["tracking_confidence"]},
        adjacent_prediction_overlap_scope="static burst repeatability between predictions; no segmentation GT or dynamic tracking validation",
        real_gt=False, real_instance_count_for_inference=1,
        old_primitive_negatives=[{"object_id":t["object_id"],"calls":t["real_yolo_calls"],
            "fresh_masks":t["fresh_predicted_masks"]} for t in old_vision],
        simulated_proxy=estimates,
        dynamic_gate=dict(status="HOLD", real_identity_instance_and_metric_3d_pose_verified=False,
            geometry_measurement_level="visible surface only; full physical carton model unavailable",
            real_cross_view_segmentation_passed=False, dynamic_stepping_executed=False))
    if not same_mask or new_mask.sum() != 5009 or not result["real_legacy_A0_reproduction"]["confidence_matches"]:
        raise ValueError("legacy A first-frame reproducibility mismatch")
    out = root/"results/yolo_domain_comparison_v3_verified"
    out.mkdir()
    (out/"summary.json").write_text(json.dumps(result, indent=2, ensure_ascii=False, allow_nan=False)+"\n")
    with (out/"static_burst_repeatability.csv").open("w",newline="") as stream:
        writer=csv.DictWriter(stream, fieldnames=list(tracks[0]))
        writer.writeheader()
        writer.writerows(tracks)
    print(json.dumps(result, ensure_ascii=False))

if __name__=="__main__":
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument("root", type=Path)
    r=parser.parse_args().root.resolve(strict=True)
    from storage_guard import verify
    verify(r)
    main(r)

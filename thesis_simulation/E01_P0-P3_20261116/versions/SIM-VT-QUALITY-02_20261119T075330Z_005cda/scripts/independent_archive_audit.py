"""Verify frozen source identities and causal archives without loading supervision arrays."""
import argparse
from collections import Counter
import hashlib
import json
import math
from pathlib import Path
import os

import numpy as np

ARCHIVE = Path("/home/zhuyupei/ssd_data/大论文/E01_P0-P3_20261116/versions/SIM-VT-TRACK-01_20261119T072254Z_4f4936")
ANCHOR_STEP = 3000
SENSITIVE_FRAMES = {"view_clip_01": set(range(50, 66)), "view_contact_01": set(range(154, 161))}
OBS_FIELDS = ("rgb", "depth", "support_mask", "prediction_mask")


def require(ok, message):
    if not ok:
        raise ValueError(message)


def digest(path):
    h = hashlib.sha256()
    with Path(path).open("rb") as stream:
        for block in iter(lambda: stream.read(2**20), b""):
            h.update(block)
    return h.hexdigest()


def read(path):
    return json.loads(path.read_text(encoding="utf-8"))


def read_rows(path):
    with path.open(encoding="utf-8") as stream:
        return [json.loads(line) for line in stream if line.strip()]


def checked_path(root, relative):
    path = root / relative
    resolved = path.resolve(strict=True)
    require(root in resolved.parents and path == resolved and path.is_file(),
            f"Path outside or not a regular artifact: {relative}")
    return path


def original_refs(root, receipt, manifest):
    seen = {}
    for record in receipt["copied_observation_payloads"]:
        arch = Path(record["archive_source"])
        alias = Path(record["vt_alias"])
        expected = record["sha256"]
        require(manifest[record["released"]] == expected, "Copy digest differs from receipt")
        for source in (arch, alias):
            if source not in seen:
                seen[source] = digest(source)
            require(seen[source] == expected, f"Archived sensor source changed: {source}")
    return seen


def time_consistent(step, sec, dt):
    return math.isclose(step * dt, sec, abs_tol=1e-9, rel_tol=0)


def margin_and_area(root, row, width, height):
    box = row["mask_bbox_xywh"]
    if box is None:
        return None, None
    mask_file = checked_path(root, row["prediction_mask"])
    mask = np.load(mask_file, allow_pickle=False)
    require(mask.dtype == np.bool_ and mask.shape == (height, width), "Mask not original bool raster")
    ys, xs = np.nonzero(mask)
    require(len(xs) > 0, "Archived non-null mask is empty")
    x, y, w, h = box
    require(box == [int(xs.min()), int(ys.min()), int(xs.max()-xs.min()+1), int(ys.max()-ys.min()+1)],
            "Stored box differs from actual mask bounds")
    return {"left": x, "top": y, "right": width-x-w, "bottom": height-y-h}, int(len(xs))


def camera_delta(curr, prev):
    if prev is None:
        return None, None
    a, b = curr["camera_pose"], prev["camera_pose"]
    p_a, p_b = np.asarray(a["position_m"]), np.asarray(b["position_m"])
    r_a = np.asarray(a["R_world_from_optical"])
    r_b = np.asarray(b["R_world_from_optical"])
    delta = r_b.T @ r_a
    angle = math.degrees(math.acos(float(np.clip((np.trace(delta)-1.)/2., -1., 1.))))
    return float(np.linalg.norm(p_a-p_b)), angle


def validate_group(root, entry, configuration, manifest, copied):
    trial = entry["trial"]
    dt = configuration["dt_s"]
    exposures = read_rows(root/"datasets/derived/observation_index"/f"{trial}.jsonl")
    approved = read_rows(root/"datasets/derived/tracker_approved_index"/f"{trial}.jsonl")
    eligible = [x for x in exposures if x["ingest_allowed"]]
    eligible_by_id = {}
    for frame in exposures:
        i = frame["frame_id"]
        require(frame["source_trial"] == trial and frame["source_group"] == entry["source_group"],
                "Physical source-group key differs")
        require(frame["ingest_allowed"] == frame["regular_sample"] == (not frame["archive_event_only"]),
                "Regular and event classification differs")
        require(frame["source_step"] <= frame["delivery_step"]
                and time_consistent(frame["source_step"], frame["source_time_s"], dt)
                and time_consistent(frame["delivery_step"], frame["delivery_time_s"], dt),
                "Invalid original clocks")
        require(frame["delivery_scope"] == "archived_nominal_offline_release_schedule"
                and frame["actual_online_prediction_delivery_ns"] is None, "Online latency scope changed")
        for field in OBS_FIELDS:
            relative = frame[field]
            if relative is not None:
                require(copied[(trial, i, field)] == relative and relative in manifest, "Observation changed")
        if frame["ingest_allowed"]:
            require(i not in eligible_by_id, "Duplicate camera exposure")
            eligible_by_id[i] = frame
    require(len({f["frame_id"] for f in exposures}) == len(exposures), "Duplicate archive ID")
    require([x["frame_id"] for x in approved] == [x["frame_id"] for x in eligible],
            "Approved ledger differs from original regular exposures")
    require(all(all(f[k] == eligible_by_id[f["frame_id"]][k] for k in f) for f in approved),
            "Approved metadata and observation metadata differ")

    pred = read_rows(root/"predictions"/f"{trial}.jsonl")
    require(len(pred) == len(eligible)*3, "Prediction length differs")
    index = {(row["frame_id"], row["method"]): row for row in pred}
    require(len(index) == len(pred), "Duplicate method/exposure")
    anchors = []
    per_method = {m: Counter() for m in ("V0", "V1", "V2")}
    last = None
    last_step = -1
    last_anchor_id = None
    last_anchor_step = None
    watched = []
    for frame in eligible:
        fi = frame["frame_id"]
        step = frame["source_step"]
        require(step > last_step, "Frame order is not unique and monotone")
        last_step = step
        if frame["accepted_detector_anchor"]:
            require(frame["detection_scheduled"] and frame["prediction_valid"] and frame["prediction_mask"],
                    "Anchor lacks archived accepted scheduled detection")
            last_anchor_id = fi
            last_anchor_step = step
            anchors.append({"frame_id": fi, "source_step": step, "delivery_step": frame["delivery_step"]})
        for method, counts in per_method.items():
            row = index[(fi, method)]
            require(row["trial"] == trial and row["source_step"] == step
                    and row["delivery_step"] == frame["delivery_step"], "Prediction source differs from camera")
            require(row["detector_valid"] == frame["accepted_detector_anchor"] and
                    row["last_detector_frame_id"] == last_anchor_id, "Detection identity overwritten")
            if last_anchor_step is not None:
                require(time_consistent(last_anchor_step, row["last_detector_success_time_s"], dt),
                        "Current tracker updated the detector clock")
            if row["visual_valid"]:
                evidence = eligible_by_id[row["evidence_frame_id"]]
                require(evidence["source_step"] == row["evidence_source_step"] and
                        evidence["delivery_step"] == row["evidence_delivery_step"] <= row["delivery_step"],
                        "Causal evidence clocks / identity failed")
            if row["tracker_valid"] and row["is_new_observation"]:
                require(row["evidence_frame_id"] == fi and row["evidence_source_step"] == step
                        and row["evidence_kind"] == "tracker", "New tracker evidence does not belong to this exposure")
                if step > ANCHOR_STEP:
                    counts["accepted_tracker_updates_after_6_s"] += 1
                counts["accepted_tracker_updates"] += 1
            counts[row["visual_quality_status"]] += 1
            if method != "V0" and fi in SENSITIVE_FRAMES.get(trial, set()):
                intrinsics = frame["camera_intrinsics"]
                margins, area = margin_and_area(root, row, intrinsics["width"], intrinsics["height"])
                motion_m, turn_deg = camera_delta(frame, last)
                watched.append({"frame_id": fi, "method": method, "source_step": step,
                                "source_time_s": frame["source_time_s"],
                                "last_detector_frame_id": last_anchor_id,
                                "tracker_status": row["visual_quality_status"],
                                "actual_predicted_mask_margin_px": margins, "actual_predicted_mask_area_px": area,
                                "camera_translation_from_previous_regular_frame_m": motion_m,
                                "camera_rotation_from_previous_regular_frame_deg": turn_deg,
                                "stored_local_diagnostics": row["diagnostics"]})
        last = frame
    return {
        "side": entry["role"],
        "source_group": entry["source_group"],
        "all_archive_rows": len(exposures),
        "regular_causal_exposure_ids": [f["frame_id"] for f in eligible],
        "excluded_event_frame_ids": [f["frame_id"] for f in exposures if not f["ingest_allowed"]],
        "legal_detector_anchors": anchors,
        "prediction_rows": len(pred),
        "per_method_counts": {m: dict(c) for m, c in per_method.items()},
        "watch_frame_observation_only_checks": watched,
    }


def run(root):
    root = root.resolve(strict=True)
    manifest_file = root / "SHA256SUMS"
    entries = [line.split("  ",1) for line in manifest_file.read_text(encoding="utf-8").splitlines() if line]
    manifest = {relative: sha for sha, relative in entries}
    require(len(entries) == len(manifest) == 2043, "Unexpected sealed TRACK-01 count")
    for relative, sha in manifest.items():
        require(digest(checked_path(root, relative)) == sha, f"Mismatch in TRACK-01: {relative}")
    tracked_ancestors = read(root/"audit/input_manifest_protection.json")
    for filename, sha in tracked_ancestors.items():
        require(digest(Path(filename)) == sha, f"Changed parent manifest: {filename}")
    seal = read(root/"audit/prediction_seal.json")
    require(seal["pre_evaluation"] and seal["all_prediction_writers_exited"], "Track prediction was not sealed")
    require(all(manifest.get(path) == sha for path, sha in seal["files_sha256"].items()),
            "TRACK-01 prediction seal and package manifest differ")
    cfg = read(root/"configs/tracking_experiments.json")
    require([item["trial"] for item in cfg["trials"]] == seal["trials"], "Different trial identities")
    require(len(set(item["source_group"] for item in cfg["trials"])) == 3, "Duplicate physical group")
    receipt = read(root/"audit/P0_input_receipt.json")
    sources = original_refs(root, receipt, manifest)
    copied = {(r["trial"],r["frame_id"],r["field"]):r["released"] for r in receipt["copied_observation_payloads"]}
    require(len(copied) == len(receipt["copied_observation_payloads"]), "Ambiguous input copy lineage")
    groups = {it["trial"]:validate_group(root, it, cfg, manifest, copied) for it in cfg["trials"]}
    return {
        "scope": "read-only original artifact hashes and regular image timing; no semantic GT use, rendering, or inference",
        "archived_track_release": str(root),
        "track_archive_manifest_sha256": digest(manifest_file),
        "all_track_artifacts_valid": len(manifest),
        "all_prediction_seal_artifacts_crosschecked_against_full_manifest": len(seal["files_sha256"]),
        "verified_parent_manifests": len(tracked_ancestors),
        "observation_payload_copy_receipts": len(copied),
        "verified_unique_original_and_alias_assets": len(sources),
        "physical_source_groups": len(groups),
        "unique_regular_causal_exposures": sum(len(g["regular_causal_exposure_ids"]) for g in groups.values()),
        "excluded_event_exposures": sum(len(g["excluded_event_frame_ids"]) for g in groups.values()),
        "current_online_latency_measured": False,
        "groups": groups,
    }


if __name__ == "__main__":
    os.environ.setdefault("OPENBLAS_NUM_THREADS", "1")
    cli = argparse.ArgumentParser(description=__doc__)
    cli.add_argument("--track-root", type=Path, default=ARCHIVE)
    cli.add_argument("--output",required=True,type=Path)
    args = cli.parse_args()
    result = run(args.track_root)
    with args.output.open("x", encoding="utf-8") as f:
        json.dump(result,f, indent=2,ensure_ascii=False, allow_nan=False)
        f.write("\n")

"""Inspect sealed error-reference coverage without prediction, rendering or integration."""
import argparse
import csv
import hashlib
import json
from pathlib import Path

VERSIONS = Path("/home/zhuyupei/ssd_data/大论文/E01_P0-P3_20261116/versions")
MAIN = VERSIONS / "SIM-E03-B-VT-01_20261119T024013Z_06829a"
ROI = VERSIONS / "SIM-E03-B-VT-01-ROI_20261119T040556Z_12de62"
CONTROL = VERSIONS / "SIM-E04-A_20261118T101611Z_abd829"


def digest(path):
    h = hashlib.sha256()
    with path.open("rb") as stream:
        for block in iter(lambda: stream.read(1024 * 1024), b""):
            h.update(block)
    return h.hexdigest()


def inventory(root):
    return dict(line.split("  ", 1)[::-1] for line in (root / "SHA256SUMS").read_text().splitlines())


def load(path):
    return json.loads(path.read_text(encoding="utf-8"))


def read_rows(path):
    with path.open(encoding="utf-8") as stream:
        return [json.loads(line) for line in stream if line.strip()]


def need(condition, message):
    if not condition:
        raise RuntimeError(message)


def audit():
    identities = {p: inventory(p) for p in (MAIN, ROI, CONTROL)}
    sources = {}

    def record(root, relative):
        path = root / relative
        identity = digest(path)
        need(identities[root].get(str(relative)) == identity, f"Seal mismatch for {path}")
        sources[str(path)] = identity
        return path

    registry = record(MAIN, Path("datasets/source_group_registry.csv"))
    with registry.open(encoding="utf-8") as stream:
        groups = [row for row in csv.DictReader(stream)
                  if row["cohort"] == "E02B_CARTON_REAL_001_PROXY" and row["condition"] == "nominal"]
    need(len(groups) == len({r["source_group"] for r in groups}) == 11, "Expected eleven nominal groups")
    reported = []
    for group in groups:
        trial = group["name"]
        physical_source = group["source_id"]
        primary = Path(group["observation_path"])
        offline = Path("datasets/supervision/per_source") / physical_source
        visual = read_rows(record(MAIN, primary / "visual_events.jsonl"))
        geometry = read_rows(record(MAIN, offline / "geometry_frames.jsonl"))
        decisions = read_rows(record(MAIN, primary / "paired_decisions.jsonl"))
        public = read_rows(record(MAIN, Path("datasets/public_physics") / (physical_source + ".jsonl")))
        geometry_by_frame = {g["frame_id"]: g for g in geometry}
        public_by_step = {p["step"]: p for p in public}
        need(all(v["source_step"] <= v["delivery_step"] for v in visual), "Visual clock order invalid")
        pose_aligned = sum(
            v["frame_id"] in geometry_by_frame and
            geometry_by_frame[v["frame_id"]]["source_step"] == v["source_step"] and
            geometry_by_frame[v["frame_id"]].get("object_pose") is not None
            for v in visual
        )
        matched_public = sum(
            dec["public_physics_step"] == dec["decision_step"] and
            dec["public_physics_step"] in public_by_step and
            public_by_step[dec["public_physics_step"]]["time_s"] == dec["decision_time_s"] and
            public_by_step[dec["public_physics_step"]].get("end_effector_pose") is not None
            for dec in decisions
        )
        reported.append({
            "trial": trial, "source_group": group["source_group"],
            "archived_original_exposures": len(visual), "archived_decisions": len(decisions),
            "object_pose_reference_at_matching_exposure_step": pose_aligned,
            "public_link6_pose_on_matching_decision_step": matched_public,
            "camera_exposure_world_pose_records": sum(v.get("camera_pose") is not None for v in visual),
            "observed_surface_centroid_optical_frame_records": sum(v.get("surface_centroid_camera_optical_m") is not None for v in visual),
            "recorded_online_inference_delivery_times": sum(v.get("real_online_inference_delivery_time_s") is not None for v in visual),
            "delivered_clock_scope": sorted({v["delivery_scope"] for v in visual}),
            "supervision_fields": sorted(set().union(*(r.keys() for r in geometry))),
        })
    protocol_path = record(MAIN, Path("configs/diagnostic_protocol.json"))
    protocol = load(protocol_path)
    quality = record(MAIN, Path("reports/SIM-E03-B-VT-01_视觉与触觉质量指标定义.md"))
    admission = record(MAIN, Path("reports/SIM-E03-B-VT-01_正式M0-M6数据准入评估.md"))
    control_path = record(CONTROL, Path("configs/control_decision_protocol.json"))
    control = load(control_path)
    need(protocol["clock_prior_source"]["sha256"] == digest(control_path), "Clock provenance changed")
    zero = load(record(ROI, Path("results/roi_summary.json")))
    need(zero["A_contact_terminal_stages"] == {"confidence_threshold": 9} and zero["B_contact_qualified"] == 0,
         "ROI status differs from sealed negative evidence")
    report = record(ROI, Path("reports/SIM-E03-B-VT-01_冻结YOLO候选与固定关注区域诊断.md"))
    return {
        "scope": "read-only review of archived reference fields, tolerances and fixed ROI negatives",
        "new_inference_calls": 0, "new_render_frames": 0, "new_mj_steps": 0,
        "new_dynamic_trials": 0, "independent_source_groups": len(reported), "row_coverage": reported,
        "findings": {
            "visual_estimate_quantity": "visible-surface centroid of prediction-mask supported depth in exposure camera optical frame",
            "offline_pose_quantity": "rigid object position and orientation, and camera-to-object-centre position at original exposures",
            "supervision_can_score_mask_iou": True,
            "independent_same_quantity_contact_time_prior_error_reference_found": False,
            "predeclared_task_localization_error_tolerance_found": False,
            "predeclared_control_motion_grade_target_localization_available": control["actual_replay_context"]["motion_grade_target_localization_available"],
            "predeclared_control_limits_are_actuator_opening_and_command_gap_limits": True,
            "archived_visual_age_window_s": protocol["visual_time_age_candidate_s"],
            "archived_tactile_age_window_s": protocol["tactile_age_s"],
            "archived_predicted_depth_gate": protocol["positive_visual_depth_score_candidate"],
            "archived_visual_delivery_is_causal_replay_not_measured_online": True,
            "independent_same_quantity_error_assessment_requires_a_fresh_eligible_prior": True,
            "no_drift_or_usable_age_limit_estimated": True,
        },
        "documentation": {"quality_definition": str(quality), "formal_admission": str(admission),
                          "negative_roi_report": str(report)},
        "roi_negative_only": {"contact_full_frame_confidence_failures": 9,
                              "otherwise_qualified_contact_frames_after_fixed_crop": 0,
                              "added_visual_priors": 0},
        "source_sha256": sources,
    }


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--out", type=Path, required=True)
    args = parser.parse_args()
    with args.out.open("x", encoding="utf-8") as out:
        json.dump(audit(), out, ensure_ascii=False, indent=2)
        out.write("\n")
